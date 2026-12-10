"""Moving swap: swap WITHOUT the TurtleBot stopping (amr_driver stop_at_station:=false, slow pass_speed).

Visual servoing on the TurtleBot's ArUco tag, with the lab 7 workspace controller:

    xi_e   = log(g_d g^-1)^vee                       g = flange pose now, g_d = where it should be
    V_s    = V_ff + Kp xi_e + Kd (xi_e - xi_e_prev) / dt + Ki xi_int
    xi_int = alpha xi_int + xi_e dt
    joint speeds = J_s(theta)^+ V_s                  spatial Jacobian, damped pseudo-inverse

g_d is over a slot of the tray: the tag's position (base_link) + tag_to_slots, moved on by pass_speed for the
image's age, tool pointing down at tray_grip_yaw. V_ff = (pass_speed, 0, 0, 0, 0, 0): the TurtleBot's known
speed along the lane. The feedback takes care of the rest (its real speed is a bit off, the tag is noisy).

1) Pick a charged pack, wait at the watch point (READY) for the TurtleBot (ARRIVING), then for its tag.
2) Once the slot is in reach, follow it: line up over the empty slot; once lined up for confirm_time
   (confident), lower, let go, rise. The same over the full slot to grab the dead pack, then lift it off.
3) Dead pack into the rack.
A pass that doesn't work out (tag lost, tray out of reach, the robot went by unseen) isn't a failure: the arm
rises, goes back to the watch point and carries on with the next pass from where it left off.

How the joint speeds reach the arm (servo_command):
  velocity    (the lab, like lab 7's PID mode): switch to forward_velocity_controller for the servoing and publish
              the speeds to /forward_velocity_controller/commands; zero them and switch back to
              scaled_joint_trajectory_controller (MoveIt's) as soon as the servoing ends, whichever way it ends.
              The real trajectory controller accepted the short trajectories below but never moved the arm (12/10).
  trajectory  (the sim, which has no controller_manager): the joint speeds go to the trajectory controller as one
              short trajectory per cycle: at qd for servo_horizon,
then slowing to a stop over another servo_horizon. The real controller rejects a trajectory whose last point
still has speed (allow_nonzero_velocity_at_trajectory_end is false), so it has to end stopped; the next cycle
replaces it long before that. If the commands stop, the arm stops. If the controller keeps rejecting them, the
pass fails (instead of 'tracking' an arm that isn't moving).
"""
import collections
import math
import queue
import time

import numpy as np

import rclpy
import rclpy.time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from battery_swap.servo import UR7E_TWISTS, error_twist, pose_matrix, quat_to_R, spatial_jacobian
from battery_swap.station import BatterySwapNode, JOINTS


class MovingSwap(BatterySwapNode):
    def __init__(self):
        super().__init__()
        param = self.declare_parameter
        # ---- Waiting for the TurtleBot (the watch point) ----
        self.look_ahead = param('look_ahead', 0.35).value  # m up the lane from the tag's spot at the station
        # Gripper turn while watching (deg): at 0 the camera is on the far side of the flange
        self.watch_yaw = math.radians(param('watch_yaw', 0.0).value)
        # Flange y while watching. Unset (nan): the camera right over the tag's line. Set it when that's out of
        # reach (the lab: with the wrist at -180 the camera is 13 cm nearer the arm than the gripper)
        self.watch_y = param('watch_y', float('nan')).value

        # ---- Visual servoing: the lab 7 workspace controller ----
        self.pass_speed = param('pass_speed', 0.05).value  # m/s toward base_link +x: amr_driver's pass_speed (V_ff)
        self.kp = param('servo_kp', 2.0).value  # lab 7's Kp
        self.ki = param('servo_ki', 1.0).value  # takes out the lag when the real speed isn't pass_speed
        self.kd = param('servo_kd', 0.0).value  # the tag is noisy: no D to start with
        self.alpha = param('servo_alpha', 0.95).value  # integral discount per cycle (anti-windup)
        self.servo_dt = param('servo_dt', 0.05).value  # s per control cycle (20 Hz)
        self.horizon = param('servo_horizon', 0.2).value  # s each short trajectory reaches ahead
        self.max_joint_speed = param('servo_max_joint_speed', 1.0).value  # rad/s, like lab 7
        # 'velocity' (the real UR: forward_velocity_controller, like lab 7) or 'trajectory' (the sim)
        self.servo_command = param('servo_command', 'trajectory').value
        if self.servo_command not in ('velocity', 'trajectory'):
            raise ValueError(f'servo_command:={self.servo_command!r}: use velocity or trajectory')
        self.velocity_pub = self.create_publisher(Float64MultiArray, '/forward_velocity_controller/commands', 10)
        self.velocity_active = False  # forward_velocity_controller is on (MoveIt can't move the arm meanwhile)
        self.max_speed = param('servo_max_speed', 0.15).value  # m/s of the flange, at most
        self.damping = param('servo_damping', 0.01).value  # damped pseudo-inverse: tames near-singular poses
        self.track_hover = param('track_hover', 0.04).value  # m above the pack tops while lining up over the tray
        # When to put the pack down: within servo_tolerance of the slot (x, y) and servo_z_tolerance of the hover,
        # on a fresh tag reading, for confirm_time without a break. 12/10: 5 mm / 5 mm / 0.5 s never happened on
        # the real arm with a moving tray and a noisy tag; 1 cm / 1 cm / 0.25 s still hovered a while; 2 cm too loose; 1.5 cm, then 1 cm (12/10)
        self.tolerance = param('servo_tolerance', 0.01).value  # m from the slot = lined up
        self.z_tolerance = param('servo_z_tolerance', 0.01).value  # m from the hover height = lined up
        self.confirm_time = param('confirm_time', 0.1).value  # s lined up before going down (= confident)
        self.lost_tolerance = param('servo_lost_tolerance', 0.02).value  # m off while lowering -> back up, line up again
        self.tag_timeout = param('tag_timeout', 0.5).value  # s without a tag reading = lost
        # ...but keep following the slot from the last reading (moved on at pass_speed) for this long before giving up
        # the pass: the lab camera lost the tag right as the gripper got over the slot, and while the arm moved fast
        self.tag_grace = param('tag_grace', 2.0).value
        # After the servoing: wait this long at most for the arm to stop before switching back to the trajectory
        # controller (a MoveIt move started while it still moved failed: 'Trajectory execution failed', 12/10)
        self.settle_timeout = param('settle_timeout', 2.0).value
        self.gripper_timeout = param('servo_gripper_timeout', 30.0).value  # s for /toggle_gripper (as set_gripper)
        # Grabbing the dead pack off the tray: keep following the slot this long after /toggle_gripper answers before
        # lifting (12/10: the arm sometimes went up before the fingers had closed)
        self.grab_settle = param('grab_settle', 0.75).value
        # Putting the charged pack on the tray: let go this much higher than release_gap (12/10: it hit the tray; 1.5 cm still pushed the TurtleBot, now 2 cm)
        self.tray_release_raise = param('tray_release_raise', 0.02).value
        # ...and come down to it slowly: the height to aim for goes down at this speed (m/s), instead of jumping
        # straight to the release height (12/10: it came down fast and went lower than asked)
        self.place_descent_speed = param('place_descent_speed', 0.02).value
        # Slot x (base_link) where the arm may follow the tray: before track_x_min it's out of reach (keep
        # waiting), past track_x_max it gives up the pass. 12/10: -0.15 -> -0.20 (start 5 cm sooner)
        self.track_x_min = param('track_x_min', -0.20).value
        self.track_x_max = param('track_x_max', 0.22).value
        # Start servoing as soon as the tag is seen, even with the slot before track_x_min (12/10: it saw the tag
        # ~8 s before the slot came in reach): the arm goes over x track_x_min and waits there
        # (lined up in y), then follows the slot once it gets there. false: wait at the watch point until then.
        self.preposition = param('preposition', True).value
        # Aim this many seconds of pass_speed ahead of the slot: the control loop always runs a little behind. 12/10: 0.03 s = 1 mm at 3.5 cm/s (0.1 s, then 0.06 s at 4 cm/s, led too much)
        self.servo_lead = param('servo_lead', 0.03).value
        # Flange height while waiting over track_x_min with the charged pack. 12/10: was the watch height (0.385),
        # where x -0.20 is ~4 mm from out of reach (J condition ~320); at 0.30 it's 25. The held pack's bottom is
        # then ~10 cm over the other pack's top (8 cm above the 0.217 hover, which itself clears it by ~2 cm)
        self.wait_z = param('wait_z', 0.30).value
        # Flange height for going between the rack and the lane (12/10): the watch height (0.385) was higher than
        # needed; at 0.30 the held pack is still ~10 cm over the TurtleBot's packs
        self.transit_z = param('transit_z', 0.30).value
        # Match the TurtleBot's heading (12/10): the tag's yaw in base_link minus tag_lane_yaw (its yaw with the
        # TurtleBot straight on the lane: 2.0 deg, tf2_echo base_link ar_marker_2) turns the wrist and the slot
        # offsets. Smoothed (each new reading moves it heading_smoothing of the way) and capped at heading_max
        self.tag_lane_yaw = math.radians(param('tag_lane_yaw', 2.0).value)
        self.heading_max = math.radians(param('heading_max', 15.0).value)
        self.heading_smoothing = param('heading_smoothing', 0.3).value
        self.heading, self.heading_stamp = 0.0, None
        # (Holding the charged pack, the arm stays at the height the servoing started at while the slot isn't in reach
        # yet, and comes down to the hover the moment it is: see _servo_loop)

    # ------------------------------------------------------------------
    # The swap
    # ------------------------------------------------------------------
    def swap(self):
        ready = [b for b, state in enumerate(self.rack) if state == 'charged']
        if not ready or 'empty' not in self.rack or self.tray.count('empty') != 1:
            self.get_logger().error(
                f'Cannot swap with rack {self.rack} and tray {self.tray}: reset the packs by hand '
                'and restart (or set rack_state / tray_state)')
            return False

        # 1) A charged pack in hand, waiting above the lane
        bay = ready[0]
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.set_rack(bay, 'empty')
        watch = self.moving_watch_point()
        # Straight up to transit_z before swinging over the lane, clear of the TurtleBot (12/10)
        self.stage = 'up from the rack'
        if not self.move_line(*self.rack_bays[bay][:2], self.transit_z):
            return self.put_back(bay)
        self.stage = 'moving to the watch point with the charged pack'
        if not self.move_to(*watch, yaw=self.watch_yaw):
            return self.put_back(bay)

        # 2) Charged pack onto the empty slot, dead pack off the full one: as many passes as it takes
        empty = self.tray.index('empty')
        todo = [('place', empty), ('grab', 1 - empty)]
        while todo:
            self.say('READY')
            outcome = self.one_pass(todo)
            if outcome == 'shutdown':
                return False
            if outcome == 'failed':
                return self.give_back(todo, bay)
            if todo:
                self.get_logger().warn(f'Not done this pass ({todo[0][0]} slot {todo[0][1]} next): '
                                       'back to the watch point for the next pass')
                if outcome == 'moved' and not self.back_to_watch(watch):
                    return self.give_back(todo, bay)
        self.say('CLEAR')
        self.say('DONE')

        # 3) Dead pack into the rack. The TurtleBot is already done, so only log a failure here.
        dead_bay = self.rack.index('empty')
        if not self.high_to_rack(dead_bay, watch):
            self.get_logger().warn('Could not get over the rack the high way: placing the dead pack directly')
        if self.place(*self.rack_bays[dead_bay], 'dead pack into bay %d' % dead_bay):
            self.set_rack(dead_bay, 'charged')  # dummy packs: back in the rack = ready for the next swap
        else:
            self.get_logger().error('Could not put the dead pack down: check the gripper and rack')
        self.go_tuck()
        self.get_logger().info(f'Swap complete. Rack {self.rack}, tray {self.tray}')
        return True

    def one_pass(self, todo):
        """Wait for the TurtleBot's pass and its tag, then servo through todo (removing what's done).
        'done', 'moved' (the pass ended first, the arm left the watch point), 'unmoved' (it didn't),
        'failed' or 'shutdown'."""
        self.stage = 'waiting for the TurtleBot to come (ARRIVING)'
        while not self.wait_for_message('ARRIVING', timeout=10.0):
            if not rclpy.ok():
                return 'shutdown'
            self.get_logger().info(f'At the watch point ({self.holding()}), waiting for the TurtleBot (ARRIVING)')

        slot = todo[0][1]
        self.stage = f'waiting for ArUco tag {self.tag_id}'
        last_log = time.time()
        while True:
            if not rclpy.ok():
                return 'shutdown'
            if self.robot_asked_again():
                # It went past without us seeing it in reach: it asks again after each pass
                self.get_logger().warn('The TurtleBot finished its pass without the tag in reach')
                return 'unmoved'
            target = self.slot_target(slot)
            if target is not None and target[2] < self.tag_timeout:
                if (self.preposition or self.track_x_min <= target[0]) and target[0] <= self.track_x_max:
                    # Right away, before the controller switch: the TurtleBot slows to pass_speed on this (12/10)
                    self.say('SWAPPING')
                    break
            if time.time() - last_log > 5.0:
                last_log = time.time()
                if target is None or target[2] >= self.tag_timeout:
                    self.get_logger().info(f'Waiting for ArUco tag {self.tag_id} ({self.holding()})')
                else:
                    self.get_logger().info(f'Tag {self.tag_id} seen: slot {slot} at x {target[0]:.3f}, following it '
                                           f'between x {self.track_x_min:.2f} and {self.track_x_max:.2f}')
            time.sleep(0.05)
        return self.servo(todo)

    def servo(self, todo):
        """Follow the tray (see _servo_loop). With servo_command velocity, the arm is on forward_velocity_controller
        only while this runs: back on the trajectory controller however it ends."""
        if self.servo_command == 'velocity' and not self.set_velocity_control(True):
            return 'failed'
        try:
            return self._servo_loop(todo)
        finally:
            self.set_velocity_control(False)

    def _servo_loop(self, todo):
        """Follow the tray with the workspace controller and work through todo. 'done', 'moved', 'failed' or
        'shutdown'."""
        F = self.fingertip_length
        self.heading, self.heading_stamp = 0.0, None  # fresh for each pass
        grab_depth = self.grab_depth(self.pack_height)
        if grab_depth is None:
            return 'failed'
        integral, xi_prev = np.zeros(6), None
        self.servo_sent, self.servo_rejected, self.servo_accepted = 0, 0, 0
        # How each accepted command ended, by the controller's error string ('' = ran to the end)
        self.servo_endings = collections.Counter()
        q_start, p_start = self.joint_positions(), None
        phase, lined_up_since, grip_future, grip_started = 'align', None, None, None
        lower_started = None  # when the lowering began (placing: the release height is approached gradually)
        lost_warned, last_log = False, 0.0
        t_prev = time.time()
        self.get_logger().info(f'Tracking: {todo[0][0]} on slot {todo[0][1]}')
        while rclpy.ok():
            t_cycle = time.time()
            dt = max(t_cycle - t_prev, 1e-3)
            t_prev = t_cycle
            kind, slot = todo[0]
            self.stage = f'visual servoing: {kind} on slot {slot} ({phase})'
            top = self.tray_slots[slot][2]
            hover_z = top + self.track_hover + F
            low_z = (top + self.release_gap + self.tray_release_raise - self.held_depth + F if kind == 'place'
                     else top - grab_depth + F)
            goal_z = low_z if phase in ('lower', 'grip') else hover_z
            if kind == 'place' and phase == 'lower':  # slowly: from the hover down at place_descent_speed
                goal_z = max(low_z, hover_z - self.place_descent_speed * (time.time() - lower_started))
            # Holding on: the gripper is working on a pack, or the dead pack is in it. Then keep going without
            # the tag or past the reach window, rather than let go of the pass.
            committed = phase == 'grip' or (kind == 'grab' and phase == 'raise')

            target = self.slot_target(slot)
            if target is None or target[2] >= self.tag_timeout:
                # Not seen lately: keep going from the last reading, moved on at pass_speed (slot_target does that),
                # for tag_grace s; once committed (gripper working, or the dead pack in it), until it's done
                # Before the slot is in reach (prepositioned at track_x_min) the tag may be out of the camera's
                # view: wait on the prediction there (the pass ends past track_x_max if it never shows up)
                in_reach = target is not None and target[0] >= self.track_x_min
                if target is None or (not committed and in_reach and target[2] >= self.tag_grace):
                    self.stop_arm()
                    seen = 'never seen' if target is None else f'not seen for {target[2]:.1f} s'
                    p_now = self.flange_pose()
                    where = '' if p_now is None else f', flange at {np.round(p_now[:3, 3], 3).tolist()}'
                    self.get_logger().warn(f'Lost ArUco tag {self.tag_id} ({phase}, {seen}{where}): '
                                           'giving up this pass')
                    return 'moved'
                if not lost_warned:
                    lost_warned = True
                    self.get_logger().warn(f'ArUco tag {self.tag_id} not seen for {target[2]:.1f} s during the {phase}: '
                                           'following its last reading at pass_speed')
            elif lost_warned:
                lost_warned = False
                self.get_logger().info(f'ArUco tag {self.tag_id} back')
            x_d, y_d = target[0] + self.pass_speed * self.servo_lead, target[1]  # a little ahead (servo_lead)
            R_d = quat_to_R(*self.down_quat(self.tray_grip_yaw + self.heading))  # turned with the TurtleBot
            if x_d > self.track_x_max and not committed:
                self.stop_arm()
                self.get_logger().warn(f'The tray went past x {self.track_x_max:.2f} before the {kind}: '
                                       'giving up this pass')
                return 'moved'

            q, g = self.joint_positions(), self.flange_pose()
            if q is None or g is None:
                self.stop_arm()
                self.get_logger().error('No joint states / flange TF: cannot servo')
                return 'failed'
            p = g[:3, 3]
            if p_start is None:
                p_start = p.copy()
                q_start = q.copy() if q_start is None else q_start
                self.get_logger().info(f'Servo start: joints {np.round(q, 3).tolist()}, flange '
                                       f'{np.round(p, 3).tolist()}')

            # The lab 7 workspace controller
            # Slot not in reach yet: hold over track_x_min (lined up in y), no feedforward
            approaching = x_d < self.track_x_min
            # Holding the charged pack: stay up at wait_z while the slot is still coming (out of reach),
            # so the pack can't hit the TurtleBot's other pack; down to the hover, ready to place, once it's tracking
            if kind == 'place' and phase == 'align' and approaching:
                goal_z = max(goal_z, self.wait_z)
            xi = error_twist(pose_matrix((max(x_d, self.track_x_min), y_d, goal_z), R_d), g)
            if xi_prev is None:
                xi_prev = xi  # no derivative kick on the first cycle
            v_ff = np.array([0.0 if approaching else self.pass_speed, 0.0, 0.0, 0.0, 0.0, 0.0])
            V = v_ff + self.kp * xi + self.kd * (xi - xi_prev) / dt + self.ki * integral
            integral = self.alpha * integral + xi * dt
            xi_prev = xi
            flange_speed = np.linalg.norm(V[:3] + np.cross(V[3:], p))  # spatial twist -> the flange's speed
            if flange_speed > self.max_speed:
                V *= self.max_speed / flange_speed
            J = spatial_jacobian(UR7E_TWISTS, q)
            qd = J.T @ np.linalg.solve(J @ J.T + self.damping ** 2 * np.eye(6), V)
            if np.abs(qd).max() > self.max_joint_speed:
                qd *= self.max_joint_speed / np.abs(qd).max()
            self.send_joint_speeds(q, qd)
            if self.servo_command == 'trajectory' and self.servo_rejected >= 10 and self.servo_accepted == 0:
                self.stop_arm()
                self.get_logger().error(
                    f'The trajectory controller rejected all {self.servo_rejected} servo commands: the arm never '
                    'moved. Look for the reason in the UR driver terminal')
                return 'failed'

            # What to do next
            e_xy = math.hypot(x_d - p[0], y_d - p[1])
            e_z = goal_z - p[2]
            if time.time() - last_log > 1.0:
                last_log = time.time()
                waiting = f' (coming: waiting at x {self.track_x_min:.2f})' if approaching else ''
                if kind == 'place' and phase == 'align' and approaching:
                    waiting += ', staying up until then'
                self.get_logger().info(f'{kind} slot {slot} ({phase}{waiting}): {e_xy * 1000:.0f} mm off, '
                                       f'{e_z * 1000:+.0f} mm to go down/up, tray at x {x_d:.3f}, '
                                       f'heading {math.degrees(self.heading):+.1f} deg, '
                                       f'fastest joint {np.abs(qd).max():.3f} rad/s, commands '
                                       f'{self.servo_accepted} accepted / {self.servo_rejected} rejected '
                                       f'of {self.servo_sent}')
                # Did the arm actually move? (commanded vs measured)
                self.get_logger().info(
                    f'  commanded joint speeds {np.round(qd, 3).tolist()} rad/s; since the start the joints moved '
                    f'{np.round(q - q_start, 3).tolist()} rad and the flange {np.linalg.norm(p - p_start) * 1000:.0f} mm; '
                    f'J condition {np.linalg.cond(J):.0f}; command endings {dict(self.servo_endings)}')
            if phase == 'align':
                # Only go down on a fresh tag reading (not on the prediction alone)
                if e_xy < self.tolerance and abs(e_z) < self.z_tolerance and target[2] < self.tag_timeout:
                    lined_up_since = lined_up_since or time.time()
                    if time.time() - lined_up_since >= self.confirm_time:
                        self.get_logger().info(f'Lined up over slot {slot} ({e_xy * 1000:.0f} mm): lowering')
                        phase, lower_started = 'lower', time.time()
                else:
                    lined_up_since = None
            elif phase == 'lower':
                if e_xy > self.lost_tolerance:
                    self.get_logger().warn(f'{e_xy * 1000:.0f} mm off while lowering: back up to line up again')
                    phase, lined_up_since = 'align', None
                elif goal_z == low_z and abs(e_z) < 0.003 and e_xy < self.tolerance:
                    close = kind == 'grab'
                    phase, grip_started, grip_done_at = 'grip', time.time(), None
                    grip_future = None if self.gripper_closed == close else \
                        self.gripper_cli.call_async(Trigger.Request())
                    self.get_logger().info(f'{"Closing on" if close else "Letting go of"} the pack in slot {slot}')
            elif phase == 'grip':
                if grip_future is None or grip_future.done():
                    res = None if grip_future is None else grip_future.result()
                    if grip_future is not None and (res is None or not res.success):
                        self.stop_arm()
                        self.get_logger().error('/toggle_gripper failed')
                        return 'failed'
                    if kind == 'grab' and grip_done_at is None:
                        grip_done_at = time.time()
                    if kind == 'place':
                        self.gripper_closed = False
                        self.set_tray(slot, 'full')
                        phase = 'raise'
                    elif time.time() - grip_done_at >= self.grab_settle:  # fingers closed: now lift
                        self.gripper_closed = True
                        self.held_depth = grab_depth
                        self.set_tray(slot, 'empty')
                        phase = 'raise'
                elif time.time() - grip_started > self.gripper_timeout:
                    self.stop_arm()
                    self.get_logger().error(f'/toggle_gripper took over {self.gripper_timeout:.0f} s')
                    return 'failed'
            elif phase == 'raise' and abs(e_z) < 0.01:
                todo.pop(0)
                if not todo:
                    self.stop_arm()
                    self.get_logger().info('Dead pack off the TurtleBot')
                    # Straight up out of the way before heading for the rack (the tray is still going by)
                    self.move_line(p[0], p[1], self.moving_watch_point()[2], self.tray_grip_yaw)
                    return 'done'
                self.get_logger().info(f'Charged pack in slot {slot}: over to the dead pack in slot {todo[0][1]}')
                phase, lined_up_since, integral = 'align', None, np.zeros(6)
            time.sleep(max(0.0, self.servo_dt - (time.time() - t_cycle)))
        self.stop_arm()
        return 'shutdown'

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def holding(self):
        return 'holding a pack' if self.gripper_closed else 'gripper empty'

    def moving_watch_point(self):
        """Flange spot to wait at, holding the charged pack: high over the lane, with the camera look_ahead up
        the lane from where the tag is at the station, so it sees the tag coming. y: watch_y, or the camera over
        the tag's line. Turned to watch_yaw."""
        tops = [top for _, _, top in self.tray_slots]
        # Where the tag is when the TurtleBot is at station_x: each slot minus its tag_to_slots offset
        tags = [(x - dx, y - dy) for (dx, dy), (x, y, _) in zip(self.tag_to_slots, self.tray_slots)]
        tag_x = sum(t[0] for t in tags) / len(tags)
        tag_y = sum(t[1] for t in tags) / len(tags)
        cx, cy = self.camera_offset_now(self.watch_yaw)
        y = tag_y - cy if math.isnan(self.watch_y) else self.watch_y
        return (tag_x - self.look_ahead - cx, y, max(tops) + 2 * self.hover + self.fingertip_length)

    def give_back(self, todo, bay):
        """The swap failed: if the charged pack is still in the gripper, back into its bay (else the station
        thinks the rack is empty and every request after fails at once). False either way."""
        if todo and todo[0][0] == 'place' and self.gripper_closed:
            self.get_logger().warn(f'Putting the charged pack back into bay {bay}')
            self.high_to_rack(bay, self.moving_watch_point())
            return self.put_back(bay)
        return False

    def high_to_rack(self, bay, watch):
        """In a straight line to the watch point's x, y at transit_z (up, and back up the lane, away from the
        TurtleBot), then over the bay at transit_z, so the way to the rack never swings low near the TurtleBot
        (12/10)."""
        self.stage = 'back over the lane, then over the rack'
        g = self.flange_pose()
        if g is None:
            return False
        above_lane = np.array([watch[0], watch[1], self.transit_z])
        if np.linalg.norm(g[:3, 3] - above_lane) > 0.01 and not self.move_line(*above_lane, self.watch_yaw):
            return False
        return self.move_to(*self.rack_bays[bay][:2], self.transit_z)

    def back_to_watch(self, watch):
        """Straight up from wherever the pass ended, then back to the watch point."""
        self.stage = 'back to the watch point'
        g = self.flange_pose()
        if g is not None and not self.move_line(g[0, 3], g[1, 3], watch[2], self.tray_grip_yaw):
            return False
        return self.move_to(*watch, yaw=self.watch_yaw)

    def robot_asked_again(self):
        """True if the TurtleBot sent REQUEST since the last look (it does after a pass without a result)."""
        asked = False
        while True:
            try:
                asked = self.inbox.get_nowait() == 'REQUEST' or asked
            except queue.Empty:
                return asked

    def tag_reading(self):
        """(image time, x, y) of the TurtleBot's tag in base_link, the newest; None if never seen. Updates
        self.heading (the TurtleBot's heading off the lane, smoothed) on each new reading."""
        try:
            tf = self.tf_buffer.lookup_transform('base_link', f'ar_marker_{self.tag_id}', rclpy.time.Time())
        except Exception:
            return None
        t = rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        if t != self.heading_stamp:
            r = tf.transform.rotation
            R = quat_to_R(r.x, r.y, r.z, r.w)
            off = math.atan2(R[1, 0], R[0, 0]) - self.tag_lane_yaw
            off = max(-self.heading_max, min(self.heading_max, math.atan2(math.sin(off), math.cos(off))))
            self.heading = off if self.heading_stamp is None else (
                self.heading + self.heading_smoothing * (off - self.heading))
            self.heading_stamp = t
        return t, tf.transform.translation.x, tf.transform.translation.y

    def slot_target(self, slot):
        """(x, y, age): where the slot is now from the newest tag reading (moved on by pass_speed for the
        reading's age), or None."""
        reading = self.tag_reading()
        if reading is None:
            return None
        t, tx, ty = reading
        age = self.now() - t
        dx, dy = self.tag_to_slots[slot]
        c, s = math.cos(self.heading), math.sin(self.heading)  # the offsets turn with the TurtleBot
        dx, dy = c * dx - s * dy, s * dx + c * dy
        return tx + dx + self.pass_speed * age, ty + dy, age

    def flange_pose(self):
        """4x4 pose of wrist_3_link (the flange) in base_link, or None."""
        try:
            tf = self.tf_buffer.lookup_transform('base_link', 'wrist_3_link', rclpy.time.Time())
        except Exception:
            return None
        r, t = tf.transform.rotation, tf.transform.translation
        return pose_matrix((t.x, t.y, t.z), quat_to_R(r.x, r.y, r.z, r.w))

    def joint_positions(self):
        js = self.joint_state
        if js is None:
            return None
        return np.array([js.position[js.name.index(j)] for j in JOINTS])

    def set_velocity_control(self, on):
        """Switch between forward_velocity_controller (on) and scaled_joint_trajectory_controller. Always zeroes the
        speeds first. True if the arm is now on the one asked for."""
        if self.servo_command != 'velocity' or on == self.velocity_active:
            return True
        self.velocity_pub.publish(Float64MultiArray(data=[0.0] * 6))
        if not on:
            self.wait_until_still()
        velocity, trajectory = 'forward_velocity_controller', 'scaled_joint_trajectory_controller'
        req = SwitchController.Request()
        req.activate_controllers = [velocity if on else trajectory]
        req.deactivate_controllers = [trajectory if on else velocity]
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        if not self.switch_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('No /controller_manager/switch_controller: cannot switch controllers')
            return False
        res = self.wait_for(self.switch_cli.call_async(req), timeout=5.0)
        if res is None or not res.ok:
            self.get_logger().error(f'Could not switch to {req.activate_controllers[0]} (from '
                                    f'{req.deactivate_controllers[0]}): check `ros2 control list_controllers`')
            return False
        self.velocity_active = on
        self.get_logger().info(f'Switched to {req.activate_controllers[0]}')
        return True

    def safe_stop(self):
        """Ctrl-C / launch exit: zero the velocity controller (it would keep the last speed forever) and give the
        arm back to the trajectory controller, which holds it where it is; plus the base class's."""
        futures = super().safe_stop()
        for _ in range(3):
            self.velocity_pub.publish(Float64MultiArray(data=[0.0] * 6))
        if self.velocity_active and self.switch_cli.service_is_ready():
            req = SwitchController.Request()
            req.activate_controllers = ['scaled_joint_trajectory_controller']
            req.deactivate_controllers = ['forward_velocity_controller']
            req.strictness = SwitchController.Request.STRICT
            req.activate_asap = True
            futures.append(self.switch_cli.call_async(req))
        return futures

    def wait_until_still(self):
        """Wait (settle_timeout at most) until /joint_states says the arm has stopped."""
        start = time.time()
        while time.time() - start < self.settle_timeout:
            js = self.joint_state
            if js is not None and len(js.velocity) == len(js.name):
                speed = max(abs(js.velocity[js.name.index(j)]) for j in JOINTS)
                if speed < 0.01:
                    return True
            time.sleep(0.02)
        self.get_logger().warn(f'The arm was still moving {self.settle_timeout:.1f} s after the servoing stopped')
        return False

    def send_joint_speeds(self, q, qd):
        """Run the joints at qd. velocity: straight to forward_velocity_controller. trajectory: for servo_horizon s,
        then slowing to a stop over another servo_horizon (the next cycle replaces it well before then), counting
        what the controller accepts and rejects."""
        if self.stopping:
            return
        if self.servo_command == 'velocity':
            self.servo_sent += 1
            self.velocity_pub.publish(Float64MultiArray(data=qd.tolist()))
            return
        T = self.horizon

        def point(positions, velocities, t):
            return JointTrajectoryPoint(positions=positions.tolist(), velocities=velocities.tolist(),
                                        time_from_start=Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9)))

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory(joint_names=JOINTS, points=[
            point(q + qd * T, qd, T),
            point(q + qd * 1.5 * T, np.zeros(6), 2 * T),  # slowing evenly from qd to 0 covers qd * T / 2
        ])
        self.servo_sent += 1
        self.exec_ac.send_goal_async(goal).add_done_callback(self._servo_goal_response)

    def _servo_result(self, future):
        res = future.result()
        if res is None:
            self.servo_endings['no result'] += 1
            return
        text = res.result.error_string or ('ran to the end' if res.result.error_code == 0 else
                                           f'error code {res.result.error_code}')
        self.servo_endings[text[:80]] += 1

    def _servo_goal_response(self, future):
        handle = future.result()
        if handle is not None and handle.accepted:
            self.servo_accepted += 1
            handle.get_result_async().add_done_callback(self._servo_result)
        else:
            self.servo_rejected += 1
            self.get_logger().warn('Servo command rejected by the trajectory controller', throttle_duration_sec=1.0)

    def stop_arm(self):
        """Hold the arm where it is (ends the servoing). velocity: zero speeds, then back to the trajectory
        controller, so MoveIt can move it again."""
        if self.servo_command == 'velocity':
            self.velocity_pub.publish(Float64MultiArray(data=[0.0] * 6))
            return self.set_velocity_control(False)
        q = self.joint_positions()
        if q is None:
            return False
        return self.execute(JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
            positions=q.tolist(), velocities=[0.0] * 6, time_from_start=Duration(sec=0, nanosec=300_000_000))]))
