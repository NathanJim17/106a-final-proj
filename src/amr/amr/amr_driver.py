"""TurtleBot driver: shuttles along a straight lane and asks the arm station for a battery swap.

States:
  CRUISE       shuttle back and forth between the lane ends at cruise speed
  GO_TO_START  battery is low: back up to the start of the lane
  WAIT_READY   hold at the start, keep publishing REQUEST until the station says READY
  PASS         drive through the station at pass speed (or, with stop_at_station, stop at it,
               announce STOPPED and wait for CLEAR), then wait at the far end for the
               station's verdict (DONE or FAILED)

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
        self.cruise_speed = self.declare_parameter("cruise_speed", 0.15).value  # m/s
        self.pass_speed = self.declare_parameter("pass_speed", 0.15).value      # m/s through the station
        self.stop_at_station = self.declare_parameter("stop_at_station", False).value
        self.low_battery = self.declare_parameter("low_battery", 0.2).value     # 0-1, like BatteryState
        self.verdict_timeout = self.declare_parameter("verdict_timeout", 10.0).value  # s at lane end

        self.state = "CRUISE"
        self.direction = 1.0     # +1 forward, -1 backward while cruising
        self.pose = None         # (x, y, yaw) from odom
        self.battery = 1.0
        self.status = None       # latest message from the station
        self.state_start = self.get_clock().now()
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
        self.status = msg.data

    
    # ---------- helpers ----------
    def set_state(self, state):
        self.get_logger().info(f"{self.state} -> {state}  (battery {self.battery * 100:.0f}%)")
        self.state = state
        self.state_start = self.get_clock().now()

    def seconds_in_state(self):
        return (self.get_clock().now() - self.state_start).nanoseconds * 1e-9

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

    
    # ---------- the state machine ----------
    def step(self):
        if self.pose is None:
            return  # no odom yet
        x = self.pose[0]

        if self.state == "CRUISE":
            if self.battery < self.low_battery:
                self.set_state("GO_TO_START")
                return
            if x >= self.lane_length:
                self.direction = -1.0
            elif x <= 0.0:
                self.direction = 1.0
            self.drive(self.direction * self.cruise_speed)

        elif self.state == "GO_TO_START":
            if x > 0.0:
                self.drive(-self.cruise_speed)
            else:
                self.stop()
                self.status = None
                self.set_state("WAIT_READY")

        elif self.state == "WAIT_READY":
            self.stop()
            if self.status == "READY":
                self.status = None
                self.request("ARRIVING")
                self.announced_stop = False
                self.set_state("PASS")
            else:
                now = self.get_clock().now()
                if self.last_request is None or (now - self.last_request).nanoseconds > 1e9:
                    self.request("REQUEST")  # repeat every second until the station answers
                    self.last_request = now