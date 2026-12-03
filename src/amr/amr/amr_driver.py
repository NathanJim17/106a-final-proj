"""TurtleBot driver: shuttles along a straight lane and gets its battery swapped without stopping.

States:
  CRUISE  shuttle back and forth between the lane ends. When the battery is low, keep driving
          and send REQUEST once a second; once the station says READY, the next forward leg
          that starts far enough before the station becomes the pass.
  PASS    drive through the station at pass speed (or, with stop_at_station, stop at it,
          announce STOPPED and wait for CLEAR), then go back to CRUISE at the far end.
          The station's verdict (DONE or FAILED) can arrive any time after that.

Talks only to /cmd_vel, /odom, /swap_battery, /swap_request and /swap_status, so it runs the
same in sim and on the real TurtleBot.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


def yaw_from_quaternion(q):
    """Heading (rad) from a quaternion, assuming the robot stays flat."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AmrDriver(Node):
    def __init__(self):
        super().__init__("amr_driver")
        # Lane, in the odom frame: the robot starts at x = 0 facing +x and drives along y = 0
        self.lane_length = self.declare_parameter("lane_length", 2.4).value    # m
        self.station_x = self.declare_parameter("station_x", 1.2).value        # m, where the arm is
        self.approach = self.declare_parameter("approach", 0.5).value          # m of run-up before the station
        self.cruise_speed = self.declare_parameter("cruise_speed", 0.15).value  # m/s
        self.pass_speed = self.declare_parameter("pass_speed", 0.15).value      # m/s through the station
        self.stop_at_station = self.declare_parameter("stop_at_station", False).value
        self.low_battery = self.declare_parameter("low_battery", 0.2).value     # 0-1, like BatteryState
        self.verdict_timeout = self.declare_parameter("verdict_timeout", 10.0).value  # s after a pass

        self.state = "CRUISE"
        self.direction = 1.0     # +1 forward, -1 backward
        self.pose = None         # (x, y, yaw) from odom
        self.battery = 1.0
        self.inbox = []          # station messages not yet handled by step()
        self.ready = False       # station said READY: a charged pack is in the gripper
        self.released = False    # station said CLEAR/DONE/FAILED during this pass
        self.got_verdict = False  # station said DONE/FAILED for the current pass
        self.pass_end = None     # when the last pass ended, while its verdict is still pending
        self.last_request = None
        self.announced_stop = False

        self.cmd_publisher = self.create_publisher(Twist, "cmd_vel", 10)
        self.request_publisher = self.create_publisher(String, "swap_request", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(BatteryState, "swap_battery", self.on_battery, 10)
        self.create_subscription(String, "swap_status", self.on_status, 10)
        self.create_timer(0.05, self.step)  # 20 Hz control loop

    # ---------- inputs ----------
    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_battery(self, msg):
        self.battery = msg.percentage

    def on_status(self, msg):
        self.inbox.append(msg.data)  # keep every message: two can arrive between ticks

    # ---------- helpers ----------
    def set_state(self, state):
        self.get_logger().info(f"{self.state} -> {state}  (battery {self.battery * 100:.0f}%)")
        self.state = state

    def request(self, text):
        self.request_publisher.publish(String(data=text))

    def drive(self, speed):
        """Drive along the lane at `speed` (negative = backward), steering back onto y = 0, yaw = 0."""
        x, y, yaw = self.pose
        cmd = Twist()
        cmd.linear.x = speed
        # Lateral error turns into a heading correction; when backing up the lateral term flips sign
        if speed != 0.0:
            cmd.angular.z = -2.0 * yaw - 3.0 * y * math.copysign(1.0, speed)
        self.cmd_publisher.publish(cmd)

    def stop(self):
        self.cmd_publisher.publish(Twist())

    def handle_inbox(self):
        """React to everything the station said since the last tick."""
        for status in self.inbox:
            if status == "READY":
                self.ready = True
            if status in ("CLEAR", "DONE", "FAILED"):
                self.released = True
            if status in ("DONE", "FAILED"):
                self.got_verdict = True
                self.pass_end = None  # verdict received
                if status == "FAILED":
                    self.get_logger().warn("Swap failed: will request again")
        self.inbox.clear()

    def seconds_since(self, stamp):
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    # ---------- the state machine ----------
    def step(self):
        if self.pose is None:
            return  # no odom yet
        x = self.pose[0]
        self.handle_inbox()
        if self.pass_end is not None and self.seconds_since(self.pass_end) > self.verdict_timeout:
            self.get_logger().warn("No verdict from the station: will request again")
            self.pass_end = None

        if self.state == "CRUISE":
            # Bounce at the lane ends
            if x >= self.lane_length:
                self.direction = -1.0
            elif x <= 0.0:
                self.direction = 1.0
            # Low battery: ask for a swap while still driving (not while a verdict is pending)
            if self.battery < self.low_battery and not self.ready and self.pass_end is None:
                if self.last_request is None or self.seconds_since(self.last_request) > 1.0:
                    self.request("REQUEST")
                    self.last_request = self.get_clock().now()
            # Station ready and we're heading forward with enough run-up: this leg is the pass
            if self.ready and self.direction > 0 and x <= self.station_x - self.approach:
                self.ready = False
                self.released = False
                self.got_verdict = False
                self.announced_stop = False
                self.request("ARRIVING")
                self.set_state("PASS")
                return
            self.drive(self.direction * self.cruise_speed)

        elif self.state == "PASS":
            if x >= self.lane_length:
                self.direction = -1.0
                # If the verdict hasn't come yet, start the clock on it
                self.pass_end = None if self.got_verdict else self.get_clock().now()
                self.set_state("CRUISE")
                return
            if self.stop_at_station and x >= self.station_x and not self.released:
                self.stop()
                if not self.announced_stop:
                    self.request("STOPPED")  # holding at the station: the arm can swap now
                    self.announced_stop = True
                return
            self.drive(self.pass_speed)


def main():
    rclpy.init()
    node = AmrDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
