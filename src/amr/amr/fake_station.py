"""Stand-in for the arm's swap station: answers the TurtleBot's handshake with fixed delays.

REQUEST  -> (prep_time)  READY          the arm would grab a charged pack here
ARRIVING (or STOPPED, with stop_at_station) -> (swap_time)  SWAPPING, CLEAR, DONE
Lets the TurtleBot side be tested before the real swap code exists.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class FakeStation(Node):
    def __init__(self):
        super().__init__("fake_station")
        self.prep_time = self.declare_parameter("prep_time", 2.0).value   # s to "grab a charged pack"
        self.swap_time = self.declare_parameter("swap_time", 8.0).value   # s from start of swap to CLEAR
        self.stop_at_station = self.declare_parameter("stop_at_station", False).value  # match the driver
        self.busy = False  # ignore repeated REQUESTs while one swap is in progress
        self.status_publisher = self.create_publisher(String, "swap_status", 10)
        self.create_subscription(String, "swap_request", self.on_request, 10)

    def say(self, text):
        self.get_logger().info(text)
        self.status_publisher.publish(String(data=text))

    def after(self, seconds, action):
        """Run `action` once, `seconds` from now (a timer that cancels itself)."""
        def fire():
            timer.cancel()
            action()
        timer = self.create_timer(seconds, fire)

    def on_request(self, msg):
        if msg.data == "REQUEST" and not self.busy:
            self.busy = True
            self.after(self.prep_time, lambda: self.say("READY"))
        elif msg.data == ("STOPPED" if self.stop_at_station else "ARRIVING"):
            self.after(self.swap_time * 0.5, lambda: self.say("SWAPPING"))
            self.after(self.swap_time, lambda: self.say("CLEAR"))
            self.after(self.swap_time + 0.5, self.finish)

    def finish(self):
        self.say("DONE")
        self.busy = False


def main():
    rclpy.init()
    node = FakeStation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
