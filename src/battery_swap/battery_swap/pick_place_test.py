"""TEMPORARY: test the swap's pick and place on one block on the table, without the TurtleBot.

Uses the battery_swap node's own pick(), place(), move_to() and gripper code, so this checks
exactly the moves the swap will make: open, move above, straight down, close, straight up, ...

Picks the block at pick_xy, puts it at place_xy, then (round_trip) brings it back and tucks.
All positions are base_link; block_top is the z of the block's TOP face. The table top is about
z -0.19 in base_link, so a 4 cm block's top is about -0.15.

First run on the real arm: hover_only:=true moves above each spot without going down, so you
can check the fingers line up with the block before trusting the descent.

  ros2 run battery_swap pick_place_test --ros-args -p hover_only:=true
  ros2 run battery_swap pick_place_test --ros-args -p pick_xy:="[0.25, 0.36]" -p place_xy:="[0.15, 0.40]"
"""
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from battery_swap.main import BatterySwapNode


class PickPlaceTest(BatterySwapNode):
    def __init__(self):
        super().__init__()
        param = self.declare_parameter
        # Defaults: block_0 in the sim, and a clear spot next to it
        self.pick_xy = list(param('pick_xy', [0.25, 0.36]).value)
        self.place_xy = list(param('place_xy', [0.15, 0.40]).value)
        self.block_top = param('block_top', -0.149).value
        self.round_trip = param('round_trip', True).value
        self.hover_only = param('hover_only', False).value
        self.done = threading.Event()

    def run(self):
        """Replaces the swap loop: one test, then exit."""
        try:
            while self.joint_state is None and rclpy.ok():
                self.done.wait(0.1)
            self.gripper_cli.wait_for_service()
            self.get_logger().info(
                f'Pick at {self.pick_xy}, place at {self.place_xy}, block top z {self.block_top}'
                + (' (HOVER ONLY)' if self.hover_only else ''))
            ok = self.go_tuck() and self.test()
            self.go_tuck()
            self.get_logger().info('TEST PASSED' if ok else 'TEST FAILED')
        finally:
            self.done.set()

    def test(self):
        a = (*self.pick_xy, self.block_top)
        b = (*self.place_xy, self.block_top)
        if self.hover_only:
            above = self.hover + self.fingertip_length
            return all(self.move_to(x, y, top + above) for x, y, top in (a, b))
        moves = [(self.pick, a, 'block'), (self.place, b, 'block')]
        if self.round_trip:
            moves += [(self.pick, b, 'block (return)'), (self.place, a, 'block (return)')]
        return all(move(*spot, what) for move, spot, what in moves)


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceTest()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=node.run, daemon=True).start()
    try:
        while rclpy.ok() and not node.done.is_set():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.ik_planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
