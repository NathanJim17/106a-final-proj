"""Moving swap: swap WITHOUT the TurtleBot stopping (amr_driver stop_at_station:=false, slow pass_speed
like 0.05).

READY above the station -> ARRIVING -> measure its speed from /odom -> plan one timed trajectory that rides
along with the tray (charged pack in, dead pack out) -> SWAPPING, play it -> CLEAR, DONE -> dead pack into
the rack. The UR's speed slider must be at 100%, or the timing slips.
The camera corrects the plan: the ArUco tag on the TurtleBot (+ tag_to_slots) says where its slots really are
as it comes up the lane.
"""
import math
import time

import numpy as np

import rclpy

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState

from battery_swap.station import BatterySwapNode, JOINTS


class MovingSwap(BatterySwapNode):
    def __init__(self):
        super().__init__()
        param = self.declare_parameter
        # ---- moving mode: swap while the TurtleBot drives past (amr_driver stop_at_station:=false) ----
        self.track_dt = param('track_dt', 0.1).value  # s between the trajectory's waypoints
        self.transit_time = param('transit_time', 2.0).value  # s from the watch point onto the tray (and off)
        self.vertical_time = param('vertical_time', 1.0).value  # s for each descend and each lift
        self.shift_time = param('shift_time', 1.0).value  # s from one slot over to the other
        self.gripper_time = param('gripper_time', 1.2).value  # s held still (on the tray) to open or close
        self.send_ahead = param('send_ahead', 0.25).value  # s: send the ride-along this early, stamped to start on time
        self.max_track_error = param('max_track_error', 0.01).value  # m: abort if odom strays from the prediction
        # The camera corrects odom's guess of the tray: while waiting, it looks look_ahead up the lane (where
        # the TurtleBot comes from) for the ArUco tag; tag + tag_to_slots = where the slots really are.
        # Odom alone isn't enough: the robot's heading drifts.
        self.look_ahead = param('look_ahead', 0.35).value  # m up the lane from the tag's spot at the station
        # Gripper turn while watching (deg): at 0 the camera is on the far side of the flange
        self.watch_yaw = math.radians(param('watch_yaw', 0.0).value)
        # Flange y while watching. Unset (nan): the camera right over the tag's line. Set it when that's out of
        # reach (the lab: with the wrist at -180 the camera is 13 cm nearer the arm than the gripper)
        self.watch_y = param('watch_y', float('nan')).value
        self.measure_timeout = param('measure_timeout', 8.0).value  # s to get a steady look at the tag
        self.max_reach_x = param('max_reach_x', 0.25).value  # base_link x the arm can still follow the tray to
        self.tray_offset = (0.0, 0.0, 0.0)  # measured tray minus odom's guess (x, y, top)

    def swap(self):
        """Swap while the TurtleBot drives past at pass_speed (amr_driver stop_at_station:=false).

        The arm doesn't chase the tray live. Once the TurtleBot is coming at a steady speed, it predicts
        from /odom where the tray will be, and plans ONE timed trajectory that rides along with it:
        onto the empty slot, down, let go, up, over to the full slot, down, grab, up and off. The
        controller plays it on the clock and the gripper is worked at the planned moments.
        """
        ready = [b for b, state in enumerate(self.rack) if state == 'charged']
        if not ready or 'empty' not in self.rack or self.tray.count('empty') != 1:
            self.get_logger().error(
                f'Cannot swap with rack {self.rack} and tray {self.tray}: reset the packs by hand '
                'and restart (or set rack_state / tray_state)')
            return False

        # 1) A charged pack in hand, waiting above the station
        bay = ready[0]
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.rack[bay] = 'empty'
        watch = self.moving_watch_point()
        self.stage = 'moving to the watch point with the charged pack'
        if not self.move_to(*watch, yaw=self.watch_yaw):
            return self.put_back(bay)
        self.say('READY')

        # 2) The TurtleBot is on its way: measure how fast it's coming, then where the dead pack really is
        self.stage = 'waiting for the TurtleBot to come (ARRIVING)'
        if not self.wait_for_message('ARRIVING'):
            return False  # only when shutting down
        self.stage = 'measuring the TurtleBot\'s speed from /odom'
        motion = self.steady_motion()
        if motion is None:
            self.get_logger().error('The TurtleBot never settled at a steady speed toward the station')
            return self.put_back(bay)
        self.get_logger().info(f'TurtleBot at odom x {motion[1]:.3f}, coming at {motion[2] * 100:.1f} cm/s')

        empty = self.tray.index('empty')
        full = 1 - empty
        self.stage = f'looking at the TurtleBot\'s ArUco tag {self.tag_id} with the camera'
        if not self.measure_tray(motion):
            return self.put_back(bay)

        # 3) Plan the whole ride-along, then check the prediction still holds just before starting
        self.stage = 'planning the ride-along'
        plan = self.moving_plan(motion, watch, empty, full)
        traj = None if plan is None else self.timed_trajectory(plan[1], plan[0])
        if traj is None:
            return self.put_back(bay)
        t_start, _, gripper_events = plan
        if t_start < self.now() + 0.3 + self.send_ahead:
            self.get_logger().error(f'Planning ran late: the ride-along should have started '
                                    f'{self.now() - t_start + 0.3 + self.send_ahead:.1f} s ago')
            return self.put_back(bay)
        while self.now() < t_start - 0.3 - self.send_ahead:
            time.sleep(0.01)
        latest = self.tray_motion()
        error = 1.0 if latest is None else latest[1] - (motion[1] + motion[2] * (latest[0] - motion[0]))
        self.get_logger().info(f'Prediction check: the TurtleBot is {error * 1000:+.0f} mm from where we expected')
        if abs(error) > self.max_track_error:
            self.get_logger().error('The TurtleBot changed speed: not swapping this pass')
            return self.put_back(bay)

        # 4) Charged pack in, dead pack out, all while it drives
        self.say('SWAPPING')
        self.stage = 'riding along: charged pack in, dead pack out'
        if not self.run_timed(traj, t_start, gripper_events):
            return False
        self.tray[empty] = 'full'
        self.tray[full] = 'empty'
        self.say('CLEAR')
        self.say('DONE')

        # 5) Dead pack into the rack. The TurtleBot is already done, so only log a failure here.
        dead_bay = self.rack.index('empty')
        if self.place(*self.rack_bays[dead_bay], 'dead pack into bay %d' % dead_bay):
            self.rack[dead_bay] = 'charged'  # dummy packs: back in the rack = ready for the next swap
        else:
            self.get_logger().error('Could not put the dead pack down: check the gripper and rack')
        self.go_tuck()
        self.get_logger().info(f'Swap complete. Rack {self.rack}, tray {self.tray}')
        return True

    def tray_motion(self, window=0.5):
        """(time, x, speed) of the TurtleBot along the lane: a line fit to the last `window` s of /odom.
        None if there isn't enough recent odom."""
        if not self.odom_history:
            return None
        newest = self.odom_history[-1][0]
        recent = [(t, x) for t, x in self.odom_history if t >= newest - window]
        if len(recent) < 3:
            return None
        ts, xs = np.array(recent).T
        speed, x_now = np.polyfit(ts - newest, xs, 1)  # slope = m/s, value at the newest time = x now
        return newest, float(x_now), float(speed)

    def steady_motion(self, timeout=6.0):
        """tray_motion() once the speed has settled (it may still be speeding up after turning
        around): two readings 0.25 s apart within 2 mm/s of each other. None if it never settles."""
        deadline = time.time() + timeout
        last = None
        while time.time() < deadline and rclpy.ok():
            time.sleep(0.25)
            motion = self.tray_motion()
            if (motion is not None and last is not None and motion[2] > 0.01
                    and abs(motion[2] - last[2]) < 0.002):
                return motion
            last = motion
        return None

    def moving_watch_point(self):
        """Flange spot to wait at in moving mode, holding the charged pack: high over the lane, with the
        camera look_ahead up the lane from where the tag is at the station, so it sees the tag coming. y: watch_y,
        or the camera over the tag's line. Turned to watch_yaw; the ride-along turns the wrist to tray_grip_yaw
        on its way onto the tray."""
        tops = [top for _, _, top in self.tray_slots]
        # Where the tag is when the TurtleBot is at station_x: each slot minus its tag_to_slots offset
        tags = [(x - dx, y - dy) for (dx, dy), (x, y, _) in zip(self.tag_to_slots, self.tray_slots)]
        tag_x = sum(t[0] for t in tags) / len(tags)
        tag_y = sum(t[1] for t in tags) / len(tags)
        cx, cy = self.camera_offset_now(self.watch_yaw)
        y = tag_y - cy if math.isnan(self.watch_y) else self.watch_y
        return (tag_x - self.look_ahead - cx, y, max(tops) + 2 * self.hover + self.fingertip_length)

    def measure_tray(self, motion):
        """Correct odom's guess of the tray with the ArUco tag. Each new tag reading + tag_to_slots says where
        the slots were when the camera took that image; compared with where odom says they were then. 5 readings
        in a row that agree within 5 mm set self.tray_offset (x, y: the pack tops stay tray_slots z). False if
        that doesn't happen in time."""
        self.tray_offset = (0.0, 0.0, 0.0)
        offsets = []
        newest = self.now()  # only images from now on (TF keeps the last reading when the tag is out of view)
        deadline = time.time() + self.measure_timeout
        while time.time() < deadline and rclpy.ok():
            tag = self.tag_transform(self.tag_id)
            # Stamped with the image's time (the camera is on this computer, so its clock matches ours)
            t = None if tag is None else rclpy.time.Time.from_msg(tag.header.stamp).nanoseconds * 1e-9
            if t is not None and t > newest:
                newest = t
                tx, ty = tag.transform.translation.x, tag.transform.translation.y
                guess = self.slots_at(t, motion)
                offsets.append(np.mean([(tx + dx - gx, ty + dy - gy)
                                        for (dx, dy), (gx, gy, _) in zip(self.tag_to_slots, guess)], axis=0))
                last = np.array(offsets[-5:])
                if len(last) == 5 and np.ptp(last, axis=0).max() < 0.005:
                    dx, dy = (float(v) for v in last.mean(axis=0))
                    self.get_logger().info(f'Camera: the tray is {dx * 1000:+.0f} mm along the lane, '
                                           f'{dy * 1000:+.0f} mm across from odom\'s guess (tag {self.tag_id})')
                    self.tray_offset = (dx, dy, 0.0)
                    return True
            time.sleep(0.02)
        self.get_logger().error(f'No steady look at ArUco tag {self.tag_id} within {self.measure_timeout:.0f} s: '
                                'is it in view from the watch point (look_ahead, watch_y)?')
        return False

    def slots_at(self, t, motion):
        """Tray slot pack tops (base_link) at time t, if the TurtleBot keeps going at the same speed,
        corrected by what the camera measured (tray_offset)."""
        t0, x0, v = motion
        shift = x0 + v * (t - t0) - self.station_x  # it drives toward base_link +x
        dx, dy, dz = self.tray_offset
        return [(x + shift + dx, y + dy, top + dz) for x, y, top in self.tray_slots]

    def moving_plan(self, motion, start, empty, full):
        """The ride-along as flange waypoints: (start time, [(t, (x, y, z, yaw)), ...], [(t, close?), ...]).

        Timed so the TurtleBot passes station_x halfway through the work on the tray, which keeps the
        arm's reach centered on the station.
        """
        F, H = self.fingertip_length, self.hover
        pick_depth = self.grab_depth(self.pack_height)
        if pick_depth is None:
            return None
        place_low = self.release_gap - self.held_depth  # fingertips vs pack top when letting go
        pick_low = -pick_depth  # ... and when grabbing

        def over(slot, height):
            """Flange `height` above a slot's pack top, riding along with the tray, turned to tray_grip_yaw."""
            def at(t):
                x, y, top = self.slots_at(t, motion)[slot]
                return np.array([x, y, top + height + F, self.tray_grip_yaw])
            return at

        def still(point):
            return lambda t: np.array(point, dtype=float)

        V, S, G = self.vertical_time, self.shift_time, self.gripper_time
        # (seconds, from, to, gripper): each move blends from one (moving) (x, y, z, yaw) to another.
        # gripper = None, or False/True to open/close at the move's start (it holds still on the tray).
        on_tray = [
            (V, over(empty, H), over(empty, place_low), None),          # charged pack down
            (G, over(empty, place_low), over(empty, place_low), False),  # let go
            (V, over(empty, place_low), over(empty, H), None),          # up
            (S, over(empty, H), over(full, H), None),                   # over to the dead pack
            (V, over(full, H), over(full, pick_low), None),             # down
            (G, over(full, pick_low), over(full, pick_low), True),       # grab
            (V, over(full, pick_low), over(full, H), None),             # up with it
        ]
        busy = sum(seconds for seconds, *_ in on_tray)
        t0, x0, v = motion
        t_on = t0 + (self.station_x - x0) / v - busy / 2  # onto the tray, half the work before the station
        earliest = self.now() + 0.8 + self.transit_time  # leave time to solve the IK and start
        if t_on < earliest:
            self.get_logger().warn(f'Starting {earliest - t_on:.1f} s later than planned (the measurement ran late)')
            t_on = earliest
        t_start = t_on - self.transit_time
        t_off = t_on + busy
        last_x = max(s[0] for s in self.slots_at(t_off, motion))
        if last_x > self.max_reach_x:
            self.get_logger().error(f'The tray would be at x {last_x:.3f} by the end, past max_reach_x '
                                    f'{self.max_reach_x:.2f}: too late to swap this pass')
            return None
        # Off the tray: stop riding along and rise to a fixed point above where the slot was
        leave = still(over(full, 2 * H)(t_off))
        # Onto the tray, turning the wrist from watch_yaw to tray_grip_yaw on the way
        segments = ([(self.transit_time, still((*start, self.watch_yaw)), over(empty, H), None)] + on_tray +
                    [(self.transit_time, over(full, H), leave, None)])

        waypoints, gripper_events = [], []
        t = t_start
        for seconds, a, b, grip in segments:
            if grip is not None:
                gripper_events.append((t, grip))
            n = max(1, round(seconds / self.track_dt))
            for k in range(1, n + 1):
                u = k / n
                s = u * u * (3 - 2 * u)  # smoothstep: starts and ends each move gently
                tk = t + u * seconds
                waypoints.append((tk, (1 - s) * a(tk) + s * b(tk)))
            t += seconds
        xs = [self.slots_at(tt, motion)[0][0] for tt in (t_on, t_off)]
        self.get_logger().info(f'Ride-along: starts in {t_start - self.now():.1f} s, {t - t_start:.1f} s long, '
                               f'tray from x {xs[0]:.3f} to {xs[1]:.3f}, {len(waypoints)} waypoints')
        return t_start, waypoints, gripper_events

    def timed_trajectory(self, waypoints, t_start):
        """IK for every waypoint, each seeded with the one before so the joints move smoothly.
        A JointTrajectory timed from t_start, or None."""
        seed = self.joint_state
        last = [seed.position[seed.name.index(j)] for j in JOINTS]
        times, path = [], []
        for t, p in waypoints:
            sol = self.ik_planner.compute_ik(seed, *(float(c) for c in p[:3]), *self.down_quat(float(p[3])))
            if sol is None:
                self.get_logger().error(f'No IK at ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}): out of reach?')
                return None
            q = [sol.position[sol.name.index(j)] for j in JOINTS]
            if max(abs(a - b) for a, b in zip(q, last)) > 0.3:
                self.get_logger().error(f'IK jumped at ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}): the arm would flip')
                return None
            times.append(t - t_start)
            path.append(q)
            last = q
            seed = JointState(name=JOINTS, position=q)
        times, path = np.array(times), np.array(path)
        speeds = np.gradient(path, times, axis=0)  # joint velocities, so the controller moves smoothly
        speeds[-1] = 0.0
        traj = JointTrajectory(joint_names=JOINTS)
        for t, q, qd in zip(times, path, speeds):
            traj.points.append(JointTrajectoryPoint(
                positions=q.tolist(), velocities=qd.tolist(),
                time_from_start=Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))))
        return traj

    def run_timed(self, traj, t_start, gripper_events):
        """Start traj at t_start and work the gripper at the planned times. True if all went to plan."""
        if not self.exec_ac.wait_for_server(timeout_sec=1.0):
            self.get_logger().error('Controller action server not available')
            return False
        # Send it early, stamped with t_start: the controller waits and starts on time. Sending it at
        # t_start would start it late by however long the goal takes to arrive (0.1 s+ = 5 mm+ at 5 cm/s).
        while self.now() < t_start - self.send_ahead:
            time.sleep(0.001)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        goal.trajectory.header.stamp = rclpy.time.Time(nanoseconds=int(t_start * 1e9)).to_msg()
        handle = self.wait_for(self.exec_ac.send_goal_async(goal), timeout=2.0)
        if handle is None or not handle.accepted:
            self.get_logger().error('Ride-along trajectory rejected')
            return False
        result_future = handle.get_result_async()
        for t_event, closed in gripper_events:
            while self.now() < t_event:
                time.sleep(0.001)
            late = self.now() - t_event
            if not self.set_gripper(closed):
                self.get_logger().error('Gripper did not respond: stopping the arm')
                handle.cancel_goal_async()
                return False
            self.get_logger().info(f'Gripper {"closed" if closed else "opened"} '
                                   f'({late * 1000:.0f} ms late to start)')
        result = self.wait_for(result_future, timeout=60.0)
        if result is None or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error('Ride-along trajectory failed')
            return False
        return True
