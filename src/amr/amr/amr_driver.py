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