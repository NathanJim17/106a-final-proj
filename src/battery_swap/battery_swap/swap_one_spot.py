"""One-spot swap: the TurtleBot STOPS and has room for only ONE pack (no two-slot tray).

The camera finds the pack on the robot, so no tray positions are needed:
  REQUEST -> READY at once (nothing in hand) -> STOPPED -> camera over the parking spot, find the pack
  (/tray_cube_pose, from a block_detector set to the robot's height) -> SWAPPING -> dead pack into the
  rack's empty bay -> charged pack from the rack onto the same spot -> tuck -> CLEAR, DONE.
"""
import time

import numpy as np

import rclpy

from battery_swap.station import BatterySwapNode


class OneSpotSwap(BatterySwapNode):
    def __init__(self):
        super().__init__()
        param = self.declare_parameter
        # ---- Where to point the camera after STOPPED ----
        # Where to point the camera after STOPPED: base_link (x, y) of the pack's usual spot.
        # Empty = the middle of tray_slots.
        self.look_at = list(param('look_at', [0.0]).value)
        self.look_height = param('look_height', 0.30).value  # flange this high above the pack's top

    def swap(self):
        """Stop-mode swap with ONE pack spot on the TurtleBot, found by the camera."""
        now = time.time()
        ready = [b for b, state in enumerate(self.rack)
                 if state == 'charged' or (state == 'charging' and now >= self.charged_since[b])]
        if not ready or 'empty' not in self.rack:
            self.get_logger().error(f'Cannot swap with rack {self.rack}: reset the packs by hand '
                                    'and restart (or set rack_state)')
            return False
        self.say('READY')  # nothing to pre-grab: the dead pack comes off first

        if not self.wait_for_message('STOPPED', self.stop_timeout):
            self.get_logger().warn(f'No STOPPED within {self.stop_timeout:.0f} s')
            return False
        spot = self.find_pack_on_robot()
        if spot is None:
            return False

        self.say('SWAPPING')
        dead_bay = self.rack.index('empty')
        if not self.pick(*spot, 'dead pack from the TurtleBot', yaw=self.tray_grip_yaw):
            return False
        if not self.place(*self.rack_bays[dead_bay], 'dead pack into bay %d' % dead_bay):
            return False
        self.rack[dead_bay] = 'charging'
        self.charged_since[dead_bay] = time.time() + self.charge_time
        bay = min(ready, key=lambda b: self.charged_since[b])
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.rack[bay] = 'empty'
        if not self.place(*spot, 'charged pack onto the TurtleBot', yaw=self.tray_grip_yaw):
            return False

        # Out of the TurtleBot's way before releasing it
        if not self.go_tuck():
            return False
        self.say('CLEAR')
        self.say('DONE')
        self.get_logger().info(f'Swap complete. Rack {self.rack}')
        return True

    def find_pack_on_robot(self, timeout=10.0):
        """Point the camera at the parking spot and return the pack's (x, y, top) on the TurtleBot.

        Uses the average of 5 readings in a row that agree within 5 mm, taken with the arm still.
        """
        if len(self.look_at) >= 2:
            lx, ly = self.look_at[:2]
        else:
            lx = sum(s[0] for s in self.tray_slots) / len(self.tray_slots)
            ly = sum(s[1] for s in self.tray_slots) / len(self.tray_slots)
        top_guess = max(s[2] for s in self.tray_slots)
        # Flange so the camera is right above the spot. Looks at grip_yaw: at tray_grip_yaw the camera is on
        # the arm side of the flange, which would then have to reach 13 cm farther out
        cx, cy = self.camera_offset_now()
        if not self.move_to(lx - cx, ly - cy,
                            top_guess + self.look_height + self.fingertip_length):
            self.get_logger().error('Could not move the camera over the parking spot')
            return None
        self.robot_readings = []
        deadline = time.time() + timeout
        while time.time() < deadline and rclpy.ok():
            readings = np.array(self.robot_readings)
            if len(readings) == 5 and np.ptp(readings, axis=0).max() < 0.005:
                x, y, top = (float(v) for v in readings.mean(axis=0))
                self.get_logger().info(f'Pack on the TurtleBot at ({x:.3f}, {y:.3f}), top z {top:.3f}')
                return x, y, top
            time.sleep(0.1)
        self.get_logger().error(f'No steady pack reading on the TurtleBot within {timeout:.0f} s. Is the '
                                'TurtleBot block_detector running (remapped to /tray_cube_pose)?')
        return None
