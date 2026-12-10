"""TurtleBot driver: shuttles along a straight lane and gets its battery swapped without stopping.

The whole swap, start to finish (pass-through mode):
  1. CRUISE: the robot shuttles back and forth along the lane (forward to the far end,
     backward to the start, repeat).
  2. The battery drops below low_battery. The robot KEEPS DRIVING and sends "REQUEST" to the
     station once a second.
  3. The arm grabs a charged pack from the rack, then answers "READY". The robot is still driving.
  4. The next time the robot is heading forward with at least `approach` meters left before the
     station, that leg becomes the pass: it sends "ARRIVING" and switches to PASS.
  5. PASS: it drives straight through the station at pass_speed. Meanwhile the arm tracks it,
     inserts the charged pack, pulls the dead one, and says "SWAPPING", "CLEAR", then "DONE".
  6. At the far end it goes back to CRUISE. "DONE" also refills the virtual battery to 100%,
     so no new request goes out.
  7. If the station says "FAILED", or says nothing within verdict_timeout seconds after the
     pass, the battery is still low, so step 2 starts again on its own (a retry).

With stop_at_station:=true (the fallback), step 5 changes: the robot stops at the arm, sends
"STOPPED", waits for "CLEAR", then drives on.

States:
  CRUISE  shuttle back and forth; request a swap when low; start a pass when the station is ready
  PASS    drive through the station (or stop at it), then return to CRUISE at the far end

Talks only to /cmd_vel, /odom, /swap_battery, /swap_request and /swap_status, so it runs the
same in sim and on the real TurtleBot.
"""
import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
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
        self.lane_length = self.declare_parameter("lane_length", 1.2).value    # m (lab table, measured 12/3; +10 cm 12/10)
        self.station_x = self.declare_parameter("station_x", 0.65).value       # m, where the arm is (lab, measured 12/3)
        self.approach = self.declare_parameter("approach", 0.5).value          # m of run-up before the station
        self.cruise_speed = self.declare_parameter("cruise_speed", 0.15).value  # m/s
        self.pass_speed = self.declare_parameter("pass_speed", 0.15).value      # m/s through the station
        # During a pass, keep cruise_speed until the arm sees the tag (SWAPPING) or, at the latest, this x; then
        # slow to pass_speed (12/10). The default (-inf) slows down for the whole pass, as before
        self.slow_down_x = self.declare_parameter("slow_down_x", -math.inf).value  # m
        self.stop_at_station = self.declare_parameter("stop_at_station", False).value
        self.low_battery = self.declare_parameter("low_battery", 0.2).value     # 0-1, like BatteryState
        self.verdict_timeout = self.declare_parameter("verdict_timeout", 10.0).value  # s after a pass

        # What the robot is doing and where it is
        self.state = "CRUISE"
        self.direction = 1.0     # +1 forward, -1 backward
        self.pose = None         # (x, y, yaw) from odom; None until the first message
        self.battery = 1.0       # 0-1, assume full until the battery node reports

        # What the station has told us. Each flag answers one yes/no question:
        self.inbox = []           # station messages that arrived since the last tick
        self.ready = False        # "Can I start a pass?"  -> station said READY (pack in gripper)
        self.released = False     # "Can I leave the arm?" -> station said CLEAR/DONE/FAILED this pass
        self.got_verdict = False  # "Did this pass get a result?" -> station said DONE/FAILED

        # "Am I still waiting for a result, and since when?"
        #   None      = not waiting (no swap going on, or the result already came)
        #   timestamp = the pass ended at this time and DONE/FAILED hasn't arrived yet.
        #               While set, no new REQUEST is sent (the battery still reads low until
        #               DONE refills it). After verdict_timeout seconds we give up and retry.
        self.pass_end = None

        self.last_request = None     # when REQUEST was last sent (to send it once a second)
        self.announced_stop = False  # STOPPED already sent this pass (stop mode)
        self.slowed = False          # already slowed to pass_speed this pass
        self.tag_seen = False        # the arm said SWAPPING this pass (it sees the tag)

        self.cmd_publisher = self.create_publisher(Twist, "cmd_vel", 10)
        self.request_publisher = self.create_publisher(String, "swap_request", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(BatteryState, "swap_battery", self.on_battery, 10)
        self.create_subscription(String, "swap_status", self.on_status, 10)
        self.create_timer(0.05, self.step)  # 20 Hz control loop: all decisions happen in step()
        self.started = self.get_clock().now()  # to log how long the first /odom took (startup delay)

    # ---------- inputs: only store what arrived; step() decides what to do ----------
    def on_odom(self, msg):
        if self.pose is None:
            self.get_logger().info(f"First /odom {self.seconds_since(self.started):.1f} s after start: driving")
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
        """Say something to the station on /swap_request."""
        self.request_publisher.publish(String(data=text))

    def drive(self, speed):
        """Drive along the lane at `speed` (negative = backward), steering back onto y = 0, yaw = 0."""
        x, y, yaw = self.pose
        cmd = Twist()
        cmd.linear.x = speed
        # Lateral error turns into a heading correction; when backing up the lateral term flips sign
        # Steering OFF for the lab test (the robot spun in circles with it on). Turn back on once the
        # signs are checked against the real robot's odom.
        # if speed != 0.0:
        #     cmd.angular.z = -2.0 * yaw - 3.0 * y * math.copysign(1.0, speed)
        self.cmd_publisher.publish(cmd)

    def stop(self):
        self.cmd_publisher.publish(Twist())

    def handle_inbox(self):
        """Turn everything the station said since the last tick into flags, then empty the inbox."""
        for status in self.inbox:
            if status == "SWAPPING":
                # The arm sees the tag and is following it: slow to the pass speed now
                self.tag_seen = True
            if status == "READY":
                # The arm is holding a charged pack: the next good forward leg can be the pass
                self.ready = True
            if status in ("CLEAR", "DONE", "FAILED"):
                # The arm is out of the way: a robot stopped at the station may drive on
                self.released = True
            if status in ("DONE", "FAILED"):
                # The swap has a result, so we're no longer waiting for one
                self.got_verdict = True
                self.pass_end = None
                if status == "FAILED":
                    # Nothing else to do: the battery is still low, so CRUISE will request again
                    self.get_logger().warn("Swap failed: will request again")
        self.inbox.clear()

    def seconds_since(self, stamp):
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    # ---------- the state machine: runs 20 times a second ----------
    def step(self):
        if self.pose is None:
            return  # no odom yet: don't move until we know where we are
        x = self.pose[0]  # how far along the lane we are

        # Read the station's messages since the last tick
        self.handle_inbox()

        # Waiting too long for a result after a pass? Give up. Clearing pass_end lets CRUISE
        #    send REQUEST again (the battery is still low), which makes it a retry.
        if self.pass_end is not None and self.seconds_since(self.pass_end) > self.verdict_timeout:
            self.get_logger().warn("No verdict from the station: will request again")
            self.pass_end = None

        # Do the current state's job for this tick
        if self.state == "CRUISE":
            # Shuttle: past the far end -> go backward; behind the start -> go forward.
            # In between, keep going the same way.
            if x >= self.lane_length:
                self.direction = -1.0
            elif x <= 0.0:
                self.direction = 1.0

            # Battery low -> ask the station for a swap, once a second, WITHOUT stopping. Skip it if
            # the station already said READY, or if we're still waiting for the last swap's result.
            if self.battery < self.low_battery and not self.ready and self.pass_end is None:
                if self.last_request is None or self.seconds_since(self.last_request) > 1.0:
                    self.request("REQUEST")
                    self.last_request = self.get_clock().now()

            # Station is READY, we're heading forward, and there's at least `approach` meters
            # before the station (time for the arm to lock on): turn this leg into the pass.
            if self.ready and self.direction > 0 and x <= self.station_x - self.approach:
                # Fresh flags for this pass
                self.ready = False
                self.released = False
                self.got_verdict = False
                self.announced_stop = False
                self.slowed = False
                self.tag_seen = False
                self.request("ARRIVING")  # tell the arm we're coming
                self.set_state("PASS")
                return  # PASS takes over on the next tick

            # Otherwise just keep shuttling
            self.drive(self.direction * self.cruise_speed)

        elif self.state == "PASS":
            # Reached the far end: the pass is over. Go back to cruising (backward leg) without
            # waiting. If DONE already came during the pass, nothing is pending; if not, start
            # the clock on the result (see pass_end in __init__).
            if x >= self.lane_length:
                self.direction = -1.0
                self.pass_end = None if self.got_verdict else self.get_clock().now()
                self.set_state("CRUISE")
                return

            # Stop mode only: at the station, stand still until the arm says CLEAR (or DONE/FAILED).
            # Tell the arm once that we've stopped, so it can start the swap. Once stopped it stays stopped
            # (announced_stop), even if odom dips back under station_x as it settles: otherwise it would
            # creep forward again and jolt.
            if self.stop_at_station and not self.released and (self.announced_stop or x >= self.station_x):
                self.stop()
                if not self.announced_stop:
                    self.request("STOPPED")
                    self.announced_stop = True
                return

            # Pass-through mode (or released in stop mode): drive through at a steady,
            # known speed so the arm can predict where the tray will be. Until the arm sees the tag (or
            # slow_down_x at the latest): cruise_speed
            if x < self.slow_down_x and not self.tag_seen:
                self.drive(self.cruise_speed)
                return
            if not self.slowed:
                why = "the arm sees the tag" if self.tag_seen else "no tag yet, slow_down_x"
                self.get_logger().info(f"Slowing to the pass speed at x {x:.2f} ({why})")
                self.slowed = True
            self.drive(self.pass_speed)


def main():
    # No rclpy signal handlers: with them, Ctrl-C shuts ROS down before the stop below can be sent, and the
    # TurtleBot keeps driving at its last /cmd_vel
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def on_sigterm(signum, frame):  # what launch sends if SIGINT didn't stop us in time
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_sigterm)

    node = AmrDriver()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)  # short waits, so Ctrl-C is handled right away
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.get_logger().warn('Stopping: zero velocity to the TurtleBot')
            for _ in range(5):  # a few times, in case one is lost
                node.stop()  # leave the robot stopped, not coasting at its last speed
                time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
