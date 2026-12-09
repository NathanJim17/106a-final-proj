"""Two-slot swap: the TurtleBot STOPS at the station and its tray has two pack slots (stop mode).

One swap, from the arm's side:
  1. Wait for "REQUEST" from the TurtleBot (/swap_request).
  2. Pick a charged pack from the rack, move above the station, answer "READY".
  3. Wait for "STOPPED": the TurtleBot is parked in front of the arm.
  4. Find the tray from the ArUco tag: hold the charged pack and wait until the camera sees it.
     use_aruco:=false finds it from /odom instead (no camera).
  5. "SWAPPING": put the charged pack in the tray's empty slot, pull the dead pack from the other.
  6. Carry the dead pack over the rack's empty bay, THEN say "CLEAR" and "DONE". The TurtleBot drives
     on under where the arm just was, so the arm has to be out of the way first.
  7. Put the dead pack down, tuck, wait for the next request.
If a move fails it says "FAILED" and tucks; the TurtleBot will ask again.
"""
import time

import rclpy

from battery_swap.station import BatterySwapNode


class TwoSlotSwap(BatterySwapNode):
    def __init__(self):
        super().__init__()
        param = self.declare_parameter
        # ---- ArUco tag on the TurtleBot: slot = tag position + offset (base_link x, y). Measure in lab ----
        # Defaults = the sim: slot 0 is 43 mm ahead of the tag and slot 1 27 mm behind it, both 130 mm farther
        # from the arm
        self.use_aruco = param('use_aruco', True).value
        offsets = param('tag_to_slots', [0.043, 0.13, -0.027, 0.13]).value
        self.tag_to_slots = [offsets[i:i + 2] for i in range(0, len(offsets), 2)]

    def swap(self):
        """One stop-mode swap. True once the TurtleBot has its charged pack."""
        ready = [b for b, state in enumerate(self.rack) if state == 'charged']
        if not ready or 'empty' not in self.rack or self.tray.count('empty') != 1:
            self.get_logger().error(
                f'Cannot swap with rack {self.rack} and tray {self.tray}: reset the packs by hand '
                'and restart (or set rack_state / tray_state)')
            return False
        F, H = self.fingertip_length, self.hover

        # 1) A charged pack in hand, waiting above the station
        bay = ready[0]
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.rack[bay] = 'empty'
        watch = self.station_watch_point()
        self.stage = 'moving above the station with the charged pack'
        if not self.move_to(*watch, yaw=self.tray_grip_yaw):
            return self.put_back(bay)
        self.say('READY')

        # 2) TurtleBot parked in front of the arm
        self.stage = 'waiting for the TurtleBot to stop (STOPPED)'
        if not self.wait_for_message('STOPPED', self.stop_timeout):
            self.get_logger().warn(f'No STOPPED within {self.stop_timeout:.0f} s')
            return self.put_back(bay)
        self.stage = f'finding the tray from ArUco tag {self.tag_id}'
        slots = self.find_tray()
        if slots is None:
            return self.put_back(bay)
        empty = self.tray.index('empty')
        full = 1 - empty

        # 3) Charged pack in, dead pack out
        self.say('SWAPPING')
        if not self.place(*slots[empty], 'charged pack into tray slot %d' % empty, yaw=self.tray_grip_yaw):
            return False
        self.tray[empty] = 'full'
        if not self.pick(*slots[full], 'dead pack from tray slot %d' % full, yaw=self.tray_grip_yaw):
            return False
        self.tray[full] = 'empty'

        # 4) Out of the TurtleBot's way before releasing it
        dead_bay = self.rack.index('empty')
        x, y, top = self.rack_bays[dead_bay]
        self.stage = 'carrying the dead pack over the rack'
        if not self.move_to(x, y, top + H + F):
            return False
        self.say('CLEAR')
        self.say('DONE')

        # 5) Dead pack into the rack. The TurtleBot is already done, so only log a failure here.
        if self.place(x, y, top, 'dead pack into bay %d' % dead_bay):
            self.rack[dead_bay] = 'charged'  # dummy packs: back in the rack = ready for the next swap
        else:
            self.get_logger().error('Could not put the dead pack down: check the gripper and rack')
        self.go_tuck()
        self.get_logger().info(f'Swap complete. Rack {self.rack}, tray {self.tray}')
        return True

    def station_watch_point(self):
        """Flange position to wait at, holding the charged pack: above the tray's middle. Turned to
        tray_grip_yaw, the camera is then right above the ArUco tag."""
        xs, ys, tops = zip(*self.tray_slots)
        return (sum(xs) / len(xs), sum(ys) / len(ys),
                max(tops) + 2 * self.hover + self.fingertip_length)

    def find_tray(self):
        """Where the tray slots are right now (pack-top centers in base_link). With the tag: waits, holding the
        charged pack, until the tag is seen and holding still, however long that takes."""
        if self.use_aruco:
            last = None
            while rclpy.ok():
                tag = self.tag_transform(self.tag_id)
                if tag is None:
                    last = None
                    self.get_logger().info(f'Waiting for ArUco tag {self.tag_id} (holding the charged pack)',
                                           throttle_duration_sec=5.0)
                else:
                    tx, ty = tag.transform.translation.x, tag.transform.translation.y
                    # STOPPED can come while the TurtleBot is still rolling: use the tag once it holds still
                    if last is not None and abs(tx - last[0]) < 0.002 and abs(ty - last[1]) < 0.002:
                        slots = [[tx + dx, ty + dy, slot[2]]
                                 for (dx, dy), slot in zip(self.tag_to_slots, self.tray_slots)]
                        self.get_logger().info(
                            f'Tray from ArUco tag {self.tag_id} at ({tx:.3f}, {ty:.3f}): ' +
                            ', '.join(f'slot {i} at ({x:.3f}, {y:.3f}, {z:.3f})'
                                      for i, (x, y, z) in enumerate(slots)))
                        return slots
                    last = (tx, ty)
                time.sleep(0.2)
            return None
        # use_aruco:=false: tray_slots, shifted by how far past station_x the robot stopped (/odom).
        # The robot drives toward base_link +x, so stopping past station_x moves the tray +x
        shift = 0.0 if self.odom_x is None else self.odom_x - self.station_x
        self.get_logger().info(f'Tray from tray_slots, shifted {shift * 100:+.1f} cm by /odom')
        return [[slot[0] + shift, slot[1], slot[2]] for slot in self.tray_slots]
