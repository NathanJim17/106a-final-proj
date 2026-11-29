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

    def on_odom(self, msg):
        """Drain in proportion to distance driven."""
        p = msg.pose.pose.position
        if self.last_xy is not None:
            moved = math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
            self.level -= self.drive_drain * moved
        self.last_xy = (p.x, p.y)

    def on_swap_status(self, msg):
        """A finished swap means a fresh pack: back to full."""
        if msg.data == "DONE":
            self.level = 100.0
            self.get_logger().info("Swap done: battery at 100%")

    def on_drain(self, request, response):
        """Demo shortcut: jump straight to the low level."""
        self.level = min(self.level, self.low_level)
        response.success = True
        response.message = f"Battery set to {self.level:.0f}%"
        return response

    def publish_battery(self):
        """Apply the idle drain and publish the level."""
        now = self.get_clock().now()
        minutes = (now - self.last_time).nanoseconds * 1e-9 / 60.0
        self.last_time = now
        self.level = max(0.0, self.level - self.idle_drain * minutes)

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.percentage = self.level / 100.0  # BatteryState uses 0.0 to 1.0
        msg.present = True
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.battery_publisher.publish(msg)

def main():
    rclpy.init()
    node = VirtualBattery()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
