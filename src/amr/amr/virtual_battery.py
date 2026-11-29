"""Virtual battery for the TurtleBot's swappable dummy pack.

The real TurtleBot battery is never swapped, so this node simulates the dummy pack's charge:
it drains with time and distance driven, publishes the level, and refills when the swap
station reports a finished swap. Works the same in sim and on the real robot.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger


class VirtualBattery(Node):
    def __init__(self):
        super().__init__("virtual_battery")
        # Drain model (percent). Defaults are fast so a demo reaches "low" in about a minute of driving
        self.idle_drain = self.declare_parameter("idle_drain_per_min", 1.0).value   # % per minute, always
        self.drive_drain = self.declare_parameter("drive_drain_per_m", 10.0).value  # % per meter driven
        self.low_level = self.declare_parameter("low_level", 20.0).value            # what "drain now" sets

        self.level = 100.0      # percent
        self.last_xy = None     # last odom position, to measure distance driven
        self.last_time = self.get_clock().now()

        self.battery_publisher = self.create_publisher(BatteryState, "swap_battery", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(String, "swap_status", self.on_swap_status, 10)
        self.create_service(Trigger, "drain_battery", self.on_drain)
        self.create_timer(0.5, self.publish_battery)  # 2 Hz
