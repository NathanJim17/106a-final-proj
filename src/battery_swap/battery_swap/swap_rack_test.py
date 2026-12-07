"""Rack test: only the first step of a swap, on the real arm, with no TurtleBot.

As soon as it starts: tuck, pick the charged pack out of the rack, hold it up for 2 s, put it back, tuck.
Every step is logged, and the end says RACK TEST PASSED or which step failed.

  ros2 launch battery_swap battery_swap.launch.py mode:=rack_test
"""
import time

import rclpy

from battery_swap.station import TUCK, JOINTS, BatterySwapNode


class RackTest(BatterySwapNode):
    def run(self):
        while self.joint_state is None and rclpy.ok():
            time.sleep(0.1)
        now = [self.joint_state.position[self.joint_state.name.index(j)] for j in JOINTS]
        self.get_logger().info('Arm joints now:  ' + ', '.join(f'{q:+.3f}' for q in now))
        self.get_logger().info('Tuck in the code: ' + ', '.join(f'{q:+.3f}' for q in TUCK))
        self.gripper_cli.wait_for_service()
        self.open_gripper_at_start()

        self.stage = 'moving to the tuck pose'
        ok = self.go_tuck()
        if not ok:
            self.get_logger().error('Could not reach the tuck pose')
        ready = [b for b, state in enumerate(self.rack) if state == 'charged']
        if ok and not ready:
            self.get_logger().error(f'No charged pack in the rack ({self.rack}): set rack_state')
            ok = False
        if ok:
            bay = ready[0]
            x, y, top = self.rack_bays[bay]
            self.get_logger().info(f'Bay {bay}: pack top at base_link ({x:.3f}, {y:.3f}, {top:.3f})')
            ok = self.pick(x, y, top, 'charged pack from bay %d' % bay)
            if ok:
                time.sleep(2.0)
                ok = self.place(x, y, top, 'charged pack back into bay %d' % bay)
        if ok:
            self.get_logger().info('RACK TEST PASSED')
        else:
            held = 'HOLDING A PACK' if self.gripper_closed else 'gripper open'
            self.get_logger().error(f'RACK TEST FAILED while: {self.stage} ({held}). Why: the error just above.')
        self.go_tuck()
