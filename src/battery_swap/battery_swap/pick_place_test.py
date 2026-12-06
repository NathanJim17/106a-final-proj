"""TEMPORARY: test the swap's pick and place on one block on the table, without the TurtleBot.

Uses the battery_swap node's own pick(), place(), move_to() and gripper code, so this checks
exactly the moves the swap will make: open, move above, straight down, close, straight up, ...

Finds the block with the camera (/cube_pose from perception's block_detector: the center of the
block's top face), picks it, puts it down place_offset away, then (round_trip) brings it back and
tucks. All positions are base_link.

Without the camera (use_camera:=false) it goes to pick_xy, and block_top is the z of the block's top
face: the table top is about z -0.19 in base_link, so -0.19 + the block's height (-0.15 for 4 cm).

  First run on the real arm, only moves above the block and the drop spot:
    ros2 run battery_swap pick_place_test --ros-args -p hover_only:=true
  Then for real:
    ros2 run battery_swap pick_place_test
  Without the camera, at a spot you give:
    ros2 run battery_swap pick_place_test --ros-args -p use_camera:=false -p pick_xy:="[0.25, 0.36]"
"""
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float32

from battery_swap.station import BatterySwapNode


class PickPlaceTest(BatterySwapNode):
    def __init__(self):
        super().__init__()
        param = self.declare_parameter
        self.use_camera = param('use_camera', True).value  # block x, y and top from /cube_pose
        self.pick_xy = list(param('pick_xy', [0.25, 0.36]).value)  # used when use_camera is false
        self.block_top = param('block_top', -0.15).value  # used when use_camera is false
        # Table top z, to work out the block's height. Updated from /table_height (block_detector).
        self.table_z = param('table_z', -0.19).value
        self.place_offset = list(param('place_offset', [-0.10, 0.0]).value)  # drop spot = block + this
        self.round_trip = param('round_trip', True).value
        self.hover_only = param('hover_only', False).value
        self.camera_timeout = param('camera_timeout', 15.0).value  # s to wait for a steady block reading

        self.cube_readings = []  # recent /cube_pose (x, y, top z), newest last
        self.create_subscription(PointStamped, '/cube_pose', self.cube_callback, 10)
        self.create_subscription(Float32, '/table_height', self.table_callback, 10)
        self.done = threading.Event()

    def cube_callback(self, msg: PointStamped):
        if msg.header.frame_id not in ('base_link', ''):
            self.get_logger().warn(f'/cube_pose is in {msg.header.frame_id}, expected base_link',
                                   throttle_duration_sec=5.0)
            return
        self.cube_readings = (self.cube_readings + [(msg.point.x, msg.point.y, msg.point.z)])[-5:]

    def table_callback(self, msg: Float32):
        self.table_z = msg.data

    def find_block(self):
        """Block (x, y, top z) from the camera: the average of 5 readings in a row that agree within 5 mm.

        Called with the arm still (tucked), so the readings aren't smeared by motion.
        """
        self.cube_readings = []  # drop anything seen while the arm was moving
        self.get_logger().info('Looking for the block on /cube_pose...')
        deadline = time.time() + self.camera_timeout
        while time.time() < deadline and rclpy.ok():
            readings = np.array(self.cube_readings)
            if len(readings) == 5 and np.ptp(readings, axis=0).max() < 0.005:
                x, y, top = readings.mean(axis=0)
                self.get_logger().info(f'Block at ({x:.3f}, {y:.3f}), top z {top:.3f}')
                return [float(x), float(y), float(top)]
            time.sleep(0.1)
        self.get_logger().error(
            f'No steady block reading within {self.camera_timeout:.0f} s. Is block_detector running, and '
            'does `ros2 topic echo /cube_pose` show the block?')
        return None

    def run(self):
        """Replaces the swap loop: one test, then exit."""
        try:
            while self.joint_state is None and rclpy.ok():
                time.sleep(0.1)
            self.gripper_cli.wait_for_service()
            self.open_gripper_at_start()
            ok = self.go_tuck() and self.test()
            self.go_tuck()
            self.get_logger().info('TEST PASSED' if ok else 'TEST FAILED')
        finally:
            self.done.set()

    def test(self):
        a = self.find_block() if self.use_camera else (*self.pick_xy, self.block_top)
        if a is None:
            return False
        b = (a[0] + self.place_offset[0], a[1] + self.place_offset[1], a[2])
        self.get_logger().info(
            f'Pick at ({a[0]:.3f}, {a[1]:.3f}), place at ({b[0]:.3f}, {b[1]:.3f}), block top z {a[2]:.3f}'
            + (' (HOVER ONLY)' if self.hover_only else ''))
        if self.hover_only:
            above = self.hover + self.fingertip_length
            return all(self.move_to(x, y, top + above) for x, y, top in (a, b))
        height = a[2] - self.table_z
        self.get_logger().info(f'Block is {height * 100:.1f} cm tall (table at z {self.table_z:.3f})')
        steps = [lambda: self.pick(*a, 'block', height), lambda: self.place(*b, 'block')]
        if self.round_trip:
            steps += [lambda: self.pick(*b, 'block (return)', height), lambda: self.place(*a, 'block (return)')]
        return all(step() for step in steps)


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
