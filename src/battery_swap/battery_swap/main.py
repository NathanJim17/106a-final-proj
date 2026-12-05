"""Battery swap station: the arm side of the TurtleBot battery hot-swap (stop mode).

Built on this package's arm code: IKPlanner for IK and planning, the trajectory action, and the
ArUco tag lookup. One swap, from the arm's side:
  1. Wait for "REQUEST" from the TurtleBot (/swap_request).
  2. Pick a charged pack from the rack, move above the station, answer "READY".
  3. Wait for "STOPPED": the TurtleBot is parked in front of the arm.
  4. Find the tray: from the ArUco tag if the camera sees it, otherwise from tray_slots shifted by
     how far past station_x the robot stopped (/odom).
  5. "SWAPPING": put the charged pack in the tray's empty slot, pull the dead pack from the other.
  6. Carry the dead pack over the rack's empty bay, THEN say "CLEAR" and "DONE". The TurtleBot drives
     on under where the arm just was, so the arm has to be out of the way first.
  7. Put the dead pack down, tuck, wait for the next request.
If a move fails it says "FAILED" and tucks; the TurtleBot will ask again.

swap_mode:=one_spot is for a TurtleBot with room for only ONE pack (no two-slot tray yet). The camera
finds the pack on the robot, so no tray positions are needed:
  REQUEST -> READY at once (nothing in hand) -> STOPPED -> camera over the parking spot, find the pack
  (/tray_cube_pose, from a block_detector set to the robot's height) -> SWAPPING -> dead pack into the
  rack's empty bay -> charged pack from the rack onto the same spot -> tuck -> CLEAR, DONE.

swap_mode:=moving swaps WITHOUT the TurtleBot stopping (amr_driver stop_at_station:=false, slow
pass_speed like 0.05): READY above the station -> ARRIVING -> measure its speed from /odom -> plan one
timed trajectory that rides along with the tray (charged pack in, dead pack out) -> SWAPPING, play it
-> CLEAR, DONE -> dead pack into the rack. The UR's speed slider must be at 100%, or the timing slips.
The camera corrects the plan: a second block_detector, set to the plate's height, reports the dead pack on
/tray_cube_pose as it comes up the lane.

All positions are pack-TOP centers in base_link (m). The station keeps track of which bays and slots
hold packs, since it's the only thing moving them. Reset by hand: charged packs in the rack with one
bay empty, the TurtleBot's pack in slot 0 (or set rack_state / tray_state to match).
"""
import math
import queue
import threading
import time

import numpy as np

import rclpy
import rclpy.time
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from controller_manager_msgs.srv import SwitchController
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from battery_swap.ik import IKPlanner

TUCK = [4.7296, -1.8401, -1.4291, -1.4021, 1.5817, -3.1329]  # lab tuck pose
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


class BatterySwapNode(Node):
    def __init__(self):
        super().__init__('battery_swap')
        param = self.declare_parameter

        # ---- Where things are: pack-top centers in base_link (m) ----
        # Flat lists, because a ROS parameter can't be a list of points: [x1, y1, z1, x2, y2, z2, ...]
        # Defaults = the sim, with the printed plate and packs (12/5): rack bays 14 cm apart on the table,
        # tray slots 70 mm apart across the robot, plate top 21.25 cm above the table
        bays = param('rack_bays', [-0.21, 0.36, -0.138, -0.35, 0.36, -0.138, -0.49, 0.36, -0.138]).value
        slots = param('tray_slots', [-0.032, 0.6114, 0.0553, -0.032, 0.5416, 0.0553]).value
        self.rack_bays = [bays[i:i + 3] for i in range(0, len(bays), 3)]
        self.tray_slots = [slots[i:i + 3] for i in range(0, len(slots), 3)]  # with the robot at station_x
        self.station_x = param('station_x', 0.65).value  # must match amr_driver's station_x

        # ---- What's where (the station updates these as it moves packs) ----
        self.rack = list(param('rack_state', ['charged', 'charged', 'empty']).value)
        self.tray = list(param('tray_state', ['full', 'empty']).value)
        # A dead pack put in the rack counts as charged again after this many seconds (the packs are
        # dummies, so this just keeps the demo going). The arm takes the pack that's charged longest.
        self.charge_time = param('charge_time', 60.0).value
        self.charged_since = [0.0] * len(self.rack_bays)  # when each bay's pack was (or will be) charged

        # ---- ArUco tag on the TurtleBot: slot = tag position + offset (base_link x, y). Measure in lab ----
        self.tag_id = param('tag_id', 5).value
        self.use_aruco = param('use_aruco', True).value
        offsets = param('tag_to_slots', [0.0, 0.035, 0.0, -0.035]).value
        self.tag_to_slots = [offsets[i:i + 2] for i in range(0, len(offsets), 2)]

        # ---- Gripper and motion ----
        self.fingertip_length = param('fingertip_length', 0.157).value  # flange -> fingertips (Robotiq Hand-E)
        self.grasp_depth = param('grasp_depth', 0.03).value  # fingertips this far below a pack's top
        # ...but never closer than this to whatever the pack sits on (short packs get a shallower grab)
        self.fingertip_clearance = param('fingertip_clearance', 0.012).value
        self.pack_height = param('pack_height', 0.03175).value  # printed pack: 101.6 x 31.75 x 31.75 mm
        self.hover = param('hover', 0.10).value  # approach height above a pack's top
        self.release_gap = param('release_gap', 0.003).value  # let go this far above the seat
        self.velocity_scaling = param('velocity_scaling', 0.3).value  # fraction of max joint speed
        self.attempts = param('plan_attempts', 3).value  # MoveIt sometimes fails at random: retry
        self.stop_timeout = param('stop_timeout', 120.0).value  # s to wait for STOPPED after READY
        # Gripper turn about vertical, in degrees. 0 = the fingers close along the lane (base_link x),
        # 90 = across it (y). Turn it when a pack is longer along the lane than the gripper opens (50 mm).
        # 90 for the printed packs: they're 101.6 mm long along the lane, so close across the 31.75 mm side.
        self.grip_yaw = math.radians(param('grip_yaw', 90.0).value)
        yaw = self.grip_yaw
        self.grip_quat = (-math.sin(yaw / 2), math.cos(yaw / 2), 0.0, 0.0)  # pointing down, turned by yaw

        # ---- moving mode: swap while the TurtleBot drives past (amr_driver stop_at_station:=false) ----
        self.arrive_timeout = param('arrive_timeout', 120.0).value  # s to wait for ARRIVING after READY
        self.track_dt = param('track_dt', 0.1).value  # s between the trajectory's waypoints
        self.transit_time = param('transit_time', 2.0).value  # s from the watch point onto the tray (and off)
        self.vertical_time = param('vertical_time', 1.0).value  # s for each descend and each lift
        self.shift_time = param('shift_time', 1.0).value  # s from one slot over to the other
        self.gripper_time = param('gripper_time', 1.2).value  # s held still (on the tray) to open or close
        self.max_track_error = param('max_track_error', 0.01).value  # m: abort if odom strays from the prediction
        # The camera corrects odom's guess of the tray: while waiting, it looks look_ahead up the lane (where
        # the TurtleBot comes from) and a block_detector set to the plate's height reports the dead pack on
        # tray_pose_topic. Odom alone isn't enough: the robot's heading drifts and the packs can slide.
        self.look_ahead = param('look_ahead', 0.35).value  # m up the lane from the station's tray
        self.measure_timeout = param('measure_timeout', 8.0).value  # s to get a steady look at the dead pack
        self.max_tray_offset = param('max_tray_offset', 0.06).value  # m: a bigger correction = saw something else
        self.max_reach_x = param('max_reach_x', 0.25).value  # base_link x the arm can still follow the tray to
        self.tray_offset = (0.0, 0.0, 0.0)  # measured tray minus odom's guess (x, y, top)

        # ---- one_spot mode: find the pack on the TurtleBot with the camera ----
        self.swap_mode = param('swap_mode', 'two_slot').value  # 'two_slot' or 'one_spot'
        # Where to point the camera after STOPPED: base_link (x, y) of the pack's usual spot.
        # Empty = the middle of tray_slots.
        self.look_at = list(param('look_at', [0.0]).value)
        self.look_height = param('look_height', 0.30).value  # flange this high above the pack's top
        self.camera_offset = list(param('camera_offset', [0.025, 0.13]).value)  # camera vs flange, base_link, grip_yaw 0
        self.robot_readings = []  # recent (x, y, top) of the pack on the TurtleBot
        self.tray_seen = []  # moving mode: (camera time, x, y, top) of the pack on the TurtleBot, newest last
        self.create_subscription(PointStamped, param('tray_pose_topic', '/tray_cube_pose').value,
                                 self.robot_pack_callback, 10)

        # ---- State shared with the callbacks ----
        self.joint_state = None
        self.odom_x = None
        self.odom_history = []  # (time we got it, odom x), newest last: for the moving swap
        # /toggle_gripper only flips the gripper and can't say which way it is, so we have to be told.
        # Set true if it's closed when the node starts: it then opens it before moving.
        self.gripper_closed = param('gripper_starts_closed', False).value
        self.held_depth = self.grasp_depth  # how deep the pack in the gripper was grabbed
        self.inbox = queue.Queue()  # TurtleBot messages; run() takes them out one at a time

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(String, '/swap_request', self.request_callback, 10)
        self.status_pub = self.create_publisher(String, '/swap_status', 10)

        self.exec_ac = ActionClient(
            self, FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )
        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')
        self.switch_cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.ik_planner = IKPlanner()
        self._switch_to_trajectory_controller()

    # ------------------------------------------------------------------
    # Callbacks: only store what arrived. run() (its own thread) decides.
    # ------------------------------------------------------------------
    def joint_state_callback(self, msg: JointState):
        # The TurtleBot publishes /joint_states too (its wheels) when it's on the same domain.
        # Only keep the arm's, or we'd plan from the wheels.
        if 'shoulder_pan_joint' in msg.name:
            self.joint_state = msg

    def robot_pack_callback(self, msg: PointStamped):
        self.robot_readings = (self.robot_readings + [(msg.point.x, msg.point.y, msg.point.z)])[-5:]
        # When the camera took it (the camera is on this computer, so its clock matches ours)
        t = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 or self.now()
        self.tray_seen = (self.tray_seen + [(t, msg.point.x, msg.point.y, msg.point.z)])[-30:]

    def odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        # Stamped with when it ARRIVED here, not msg.header.stamp: the TurtleBot's clock (its own
        # computer) isn't synced with ours. Network delay is ~10-50 ms = under 3 mm at 5 cm/s.
        self.odom_history = (self.odom_history + [(self.now(), self.odom_x)])[-20:]

    def request_callback(self, msg: String):
        self.inbox.put(msg.data)

    def say(self, text):
        """Tell the TurtleBot something on /swap_status (and log it)."""
        self.get_logger().info(f'-> {text}')
        self.status_pub.publish(String(data=text))

    def wait_for_message(self, word, timeout=None):
        """Block until the TurtleBot says `word`. False if `timeout` seconds pass first."""
        deadline = None if timeout is None else time.time() + timeout
        while rclpy.ok():
            remaining = None if deadline is None else deadline - time.time()
            if remaining is not None and remaining <= 0:
                return False
            try:
                if self.inbox.get(timeout=remaining if remaining is not None else 1.0) == word:
                    return True
            except queue.Empty:
                pass
        return False

    # ------------------------------------------------------------------
    # The swap
    # ------------------------------------------------------------------
    def run(self):
        """Main loop: tuck, then one swap per request, forever."""
        while self.joint_state is None and rclpy.ok():
            time.sleep(0.1)
        self.gripper_cli.wait_for_service()
        self.open_gripper_at_start()
        if not self.go_tuck():
            self.get_logger().warn('Could not reach the tuck pose; continuing anyway')
        while rclpy.ok():
            self.get_logger().info(f'Waiting for a swap request (rack {self.rack}, tray {self.tray})')
            if not self.wait_for_message('REQUEST'):
                return
            swap = {'one_spot': self.swap_one_spot, 'moving': self.swap_moving}.get(self.swap_mode, self.swap)
            if not swap():
                self.say('FAILED')
                self.go_tuck()

    def swap(self):
        """One stop-mode swap. True once the TurtleBot has its charged pack."""
        now = time.time()
        ready = [b for b, state in enumerate(self.rack)
                 if state == 'charged' or (state == 'charging' and now >= self.charged_since[b])]
        if not ready or 'empty' not in self.rack or self.tray.count('empty') != 1:
            self.get_logger().error(
                f'Cannot swap with rack {self.rack} and tray {self.tray}: reset the packs by hand '
                'and restart (or set rack_state / tray_state)')
            return False
        F, H = self.fingertip_length, self.hover

        # 1) A charged pack in hand, waiting above the station
        bay = min(ready, key=lambda b: self.charged_since[b])
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.rack[bay] = 'empty'
        watch = self.station_watch_point()
        if not self.move_to(*watch):
            return self.put_back(bay)
        self.say('READY')

        # 2) TurtleBot parked in front of the arm
        if not self.wait_for_message('STOPPED', self.stop_timeout):
            self.get_logger().warn(f'No STOPPED within {self.stop_timeout:.0f} s')
            return self.put_back(bay)
        slots = self.find_tray()
        empty = self.tray.index('empty')
        full = 1 - empty

        # 3) Charged pack in, dead pack out
        self.say('SWAPPING')
        if not self.place(*slots[empty], 'charged pack into tray slot %d' % empty):
            return False
        self.tray[empty] = 'full'
        if not self.pick(*slots[full], 'dead pack from tray slot %d' % full):
            return False
        self.tray[full] = 'empty'

        # 4) Out of the TurtleBot's way before releasing it
        dead_bay = self.rack.index('empty')
        x, y, top = self.rack_bays[dead_bay]
        if not self.move_to(x, y, top + H + F):
            return False
        self.say('CLEAR')
        self.say('DONE')

        # 5) Dead pack into the rack. The TurtleBot is already done, so only log a failure here.
        if self.place(x, y, top, 'dead pack into bay %d' % dead_bay):
            self.rack[dead_bay] = 'charging'
            self.charged_since[dead_bay] = time.time() + self.charge_time
        else:
            self.get_logger().error('Could not put the dead pack down: check the gripper and rack')
        self.go_tuck()
        self.get_logger().info(f'Swap complete. Rack {self.rack}, tray {self.tray}')
        return True

    def swap_one_spot(self):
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
        if not self.pick(*spot, 'dead pack from the TurtleBot'):
            return False
        if not self.place(*self.rack_bays[dead_bay], 'dead pack into bay %d' % dead_bay):
            return False
        self.rack[dead_bay] = 'charging'
        self.charged_since[dead_bay] = time.time() + self.charge_time
        bay = min(ready, key=lambda b: self.charged_since[b])
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.rack[bay] = 'empty'
        if not self.place(*spot, 'charged pack onto the TurtleBot'):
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
        # Flange so the camera is right above the spot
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

    # ------------------------------------------------------------------
    # Moving swap: the TurtleBot doesn't stop
    # ------------------------------------------------------------------
    def swap_moving(self):
        """Swap while the TurtleBot drives past at pass_speed (amr_driver stop_at_station:=false).

        The arm doesn't chase the tray live. Once the TurtleBot is coming at a steady speed, it predicts
        from /odom where the tray will be, and plans ONE timed trajectory that rides along with it:
        onto the empty slot, down, let go, up, over to the full slot, down, grab, up and off. The
        controller plays it on the clock and the gripper is worked at the planned moments.
        """
        now = time.time()
        ready = [b for b, state in enumerate(self.rack)
                 if state == 'charged' or (state == 'charging' and now >= self.charged_since[b])]
        if not ready or 'empty' not in self.rack or self.tray.count('empty') != 1:
            self.get_logger().error(
                f'Cannot swap with rack {self.rack} and tray {self.tray}: reset the packs by hand '
                'and restart (or set rack_state / tray_state)')
            return False

        # 1) A charged pack in hand, waiting above the station
        bay = min(ready, key=lambda b: self.charged_since[b])
        if not self.pick(*self.rack_bays[bay], 'charged pack from bay %d' % bay):
            return False
        self.rack[bay] = 'empty'
        watch = self.moving_watch_point()
        if not self.move_to(*watch):
            return self.put_back(bay)
        self.say('READY')

        # 2) The TurtleBot is on its way: measure how fast it's coming, then where the dead pack really is
        if not self.wait_for_message('ARRIVING', self.arrive_timeout):
            self.get_logger().warn(f'No ARRIVING within {self.arrive_timeout:.0f} s')
            return self.put_back(bay)
        motion = self.steady_motion()
        if motion is None:
            self.get_logger().error('The TurtleBot never settled at a steady speed toward the station')
            return self.put_back(bay)
        self.get_logger().info(f'TurtleBot at odom x {motion[1]:.3f}, coming at {motion[2] * 100:.1f} cm/s')

        empty = self.tray.index('empty')
        full = 1 - empty
        if not self.measure_tray(motion, full):
            return self.put_back(bay)

        # 3) Plan the whole ride-along, then check the prediction still holds just before starting
        plan = self.moving_plan(motion, watch, empty, full)
        traj = None if plan is None else self.timed_trajectory(plan[1], plan[0])
        if traj is None:
            return self.put_back(bay)
        t_start, _, gripper_events = plan
        if t_start < self.now() + 0.3:
            self.get_logger().error(f'Planning ran late: the ride-along should have started '
                                    f'{self.now() - t_start + 0.3:.1f} s ago')
            return self.put_back(bay)
        while self.now() < t_start - 0.3:
            time.sleep(0.01)
        latest = self.tray_motion()
        error = 1.0 if latest is None else latest[1] - (motion[1] + motion[2] * (latest[0] - motion[0]))
        self.get_logger().info(f'Prediction check: the TurtleBot is {error * 1000:+.0f} mm from where we expected')
        if abs(error) > self.max_track_error:
            self.get_logger().error('The TurtleBot changed speed: not swapping this pass')
            return self.put_back(bay)

        # 4) Charged pack in, dead pack out, all while it drives
        self.say('SWAPPING')
        if not self.run_timed(traj, t_start, gripper_events):
            return False
        self.tray[empty] = 'full'
        self.tray[full] = 'empty'
        self.say('CLEAR')
        self.say('DONE')

        # 5) Dead pack into the rack. The TurtleBot is already done, so only log a failure here.
        dead_bay = self.rack.index('empty')
        if self.place(*self.rack_bays[dead_bay], 'dead pack into bay %d' % dead_bay):
            self.rack[dead_bay] = 'charging'
            self.charged_since[dead_bay] = time.time() + self.charge_time
        else:
            self.get_logger().error('Could not put the dead pack down: check the gripper and rack')
        self.go_tuck()
        self.get_logger().info(f'Swap complete. Rack {self.rack}, tray {self.tray}')
        return True

    def now(self):
        """Seconds on the node's clock (the one /odom arrival times are on)."""
        return self.get_clock().now().nanoseconds * 1e-9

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

    def camera_offset_now(self):
        """Where the camera is from the flange (base_link x, y), turned with the gripper (grip_yaw)."""
        c, s = math.cos(self.grip_yaw), math.sin(self.grip_yaw)
        ox, oy = self.camera_offset
        return c * ox - s * oy, s * ox + c * oy

    def moving_watch_point(self):
        """Flange spot to wait at in moving mode, holding the charged pack: high over the lane, with the
        camera look_ahead up the lane from the station's tray so it sees the dead pack coming."""
        xs, ys, tops = zip(*self.tray_slots)
        cx, cy = self.camera_offset_now()
        return (sum(xs) / len(xs) - self.look_ahead - cx, sum(ys) / len(ys) - cy,
                max(tops) + 2 * self.hover + self.fingertip_length)

    def measure_tray(self, motion, slot):
        """Correct odom's guess of the tray with the camera. Each /tray_cube_pose reading (the dead pack in
        `slot`) is compared with where odom says that slot was when the camera saw it; 5 readings in a
        row that agree within 5 mm set self.tray_offset. False if that doesn't happen in time."""
        self.tray_offset = (0.0, 0.0, 0.0)
        self.tray_seen = []
        deadline = time.time() + self.measure_timeout
        while time.time() < deadline and rclpy.ok():
            offsets = []
            for t, x, y, top in self.tray_seen:
                sx, sy, stop = self.slots_at(t, motion)[slot]
                offsets.append((x - sx, y - sy, top - stop))
            if len(offsets) >= 5:
                last = np.array(offsets[-5:])
                if np.ptp(last[:, :2], axis=0).max() < 0.005:
                    dx, dy, dz = (float(v) for v in last.mean(axis=0))
                    self.get_logger().info(f'Camera: dead pack is {dx * 1000:+.0f} mm along the lane, '
                                           f'{dy * 1000:+.0f} mm across, {dz * 1000:+.0f} mm up from odom\'s guess')
                    if max(abs(dx), abs(dy), abs(dz)) > self.max_tray_offset:
                        self.get_logger().error('That is too far off to be the dead pack: check the tray '
                                                'block_detector (heights) and tray_slots')
                        return False
                    self.tray_offset = (dx, dy, dz)
                    return True
            time.sleep(0.05)
        self.get_logger().error(f'No steady look at the dead pack within {self.measure_timeout:.0f} s. Is the '
                                'tray block_detector running (remapped to /tray_cube_pose, max_size 0.12)?')
        return False

    def slots_at(self, t, motion):
        """Tray slot pack tops (base_link) at time t, if the TurtleBot keeps going at the same speed,
        corrected by what the camera measured (tray_offset)."""
        t0, x0, v = motion
        shift = x0 + v * (t - t0) - self.station_x  # it drives toward base_link +x
        dx, dy, dz = self.tray_offset
        return [(x + shift + dx, y + dy, top + dz) for x, y, top in self.tray_slots]

    def moving_plan(self, motion, start, empty, full):
        """The ride-along as flange waypoints: (start time, [(t, xyz), ...], [(t, close?), ...]).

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
            """Flange `height` above a slot's pack top, riding along with the tray."""
            def at(t):
                x, y, top = self.slots_at(t, motion)[slot]
                return np.array([x, y, top + height + F])
            return at

        def still(point):
            return lambda t: np.array(point, dtype=float)

        V, S, G = self.vertical_time, self.shift_time, self.gripper_time
        # (seconds, from, to, gripper): each move blends from one (moving) point to another.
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
        segments = ([(self.transit_time, still(start), over(empty, H), None)] + on_tray +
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
            sol = self.ik_planner.compute_ik(seed, *(float(c) for c in p), *self.grip_quat)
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
        while self.now() < t_start:
            time.sleep(0.001)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj  # header.stamp left at 0 = start as soon as it arrives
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

    def put_back(self, bay):
        """The swap is off before it started: return the charged pack to its bay."""
        x, y, top = self.rack_bays[bay]
        if self.place(x, y, top, 'charged pack back into bay %d' % bay):
            self.rack[bay] = 'charged'
        return False

    def station_watch_point(self):
        """Flange position to wait at, holding the charged pack: above the tray's middle."""
        xs, ys, tops = zip(*self.tray_slots)
        return (sum(xs) / len(xs), sum(ys) / len(ys),
                max(tops) + 2 * self.hover + self.fingertip_length)

    def find_tray(self):
        """Where the tray slots are right now (pack-top centers in base_link)."""
        if self.use_aruco:
            deadline = time.time() + 2.0
            while time.time() < deadline:
                tag = self.tag_transform(self.tag_id)
                if tag is not None:
                    tx, ty = tag.transform.translation.x, tag.transform.translation.y
                    self.get_logger().info(f'Tray from ArUco tag {self.tag_id} at ({tx:.3f}, {ty:.3f})')
                    return [[tx + dx, ty + dy, slot[2]]
                            for (dx, dy), slot in zip(self.tag_to_slots, self.tray_slots)]
                time.sleep(0.1)
            self.get_logger().warn('ArUco tag not seen: using tray_slots and /odom')
        # The robot drives toward base_link +x, so stopping past station_x moves the tray +x
        shift = 0.0 if self.odom_x is None else self.odom_x - self.station_x
        self.get_logger().info(f'Tray from tray_slots, shifted {shift * 100:+.1f} cm by /odom')
        return [[slot[0] + shift, slot[1], slot[2]] for slot in self.tray_slots]

    # ------------------------------------------------------------------
    # Pick and place: straight down, grab or release, straight up
    # ------------------------------------------------------------------
    def grab_depth(self, height):
        """How far below the top to grab something `height` tall: grasp_depth, or shallower so the
        fingertips stay fingertip_clearance above what it sits on. None if it's too short to grab."""
        depth = min(self.grasp_depth, height - self.fingertip_clearance)
        if depth < 0.008:
            self.get_logger().error(f'{height * 100:.1f} cm is too short to grab (fingers would only get '
                                    f'{max(depth, 0) * 1000:.0f} mm of it)')
            return None
        if depth < self.grasp_depth:
            self.get_logger().info(f'{height * 100:.1f} cm tall: grabbing {depth * 100:.1f} cm deep '
                                   f'instead of {self.grasp_depth * 100:.1f}')
        return depth

    def pick(self, x, y, top, what='pack', height=None):
        """Pick something whose top is at (x, y, top). height defaults to pack_height."""
        D = self.grab_depth(self.pack_height if height is None else height)
        if D is None:
            return False
        self.held_depth = D  # place() lowers it back down by the same amount
        F, H = self.fingertip_length, self.hover
        return self.steps(f'pick {what}', [
            ('open gripper', lambda: self.set_gripper(False)),
            ('move above', lambda: self.move_to(x, y, top + H + F)),
            ('descend', lambda: self.move_line(x, y, top - D + F)),
            ('close gripper', lambda: self.set_gripper(True)),
            ('lift', lambda: self.move_line(x, y, top + H + F)),
        ])

    def place(self, x, y, top, what='pack'):
        """Put what's in the gripper down with its top at (x, y, top)."""
        F, H, D = self.fingertip_length, self.hover, self.held_depth
        return self.steps(f'place {what}', [
            ('move above', lambda: self.move_to(x, y, top + H + F)),
            ('lower', lambda: self.move_line(x, y, top + self.release_gap - D + F)),
            ('open gripper', lambda: self.set_gripper(False)),
            ('lift', lambda: self.move_line(x, y, top + H + F)),
        ])

    def steps(self, name, named_steps):
        self.get_logger().info(name)
        for step_name, step in named_steps:
            if not step():
                self.get_logger().error(f'{name}: failed to {step_name}')
                return False
        return True

    # ------------------------------------------------------------------
    # Arm motion (blocking; called from run()'s thread while main() spins the node)
    # ------------------------------------------------------------------
    def move_to(self, x, y, z):
        """Plan and execute a collision-free move of the flange to (x, y, z), tool pointing down."""
        for attempt in range(self.attempts):
            target = self.ik_planner.compute_ik(self.joint_state, x, y, z, *self.grip_quat)
            if target is not None:
                traj = self.ik_planner.plan_to_joints(target, self.velocity_scaling)
                if traj is not None and self.execute(traj.joint_trajectory):
                    return True
            self.get_logger().warn(f'Move to ({x:.3f}, {y:.3f}, {z:.3f}) failed (attempt {attempt + 1})')
        return False

    def move_line(self, x, y, z):
        """Move the flange in a straight line to (x, y, z): for going down to and up from a pack."""
        traj = self.ik_planner.plan_line(self.joint_state, x, y, z, *self.grip_quat)
        return traj is not None and self.execute(traj)

    def go_tuck(self):
        tuck = JointState(name=JOINTS, position=TUCK)
        for _ in range(self.attempts):
            traj = self.ik_planner.plan_to_joints(tuck, self.velocity_scaling)
            if traj is not None and self.execute(traj.joint_trajectory):
                return True
        return False

    def execute(self, joint_traj):
        """Send a trajectory to the controller and wait until it finishes."""
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Controller action server not available')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj
        handle = self.wait_for(self.exec_ac.send_goal_async(goal))
        if handle is None or not handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            return False
        result = self.wait_for(handle.get_result_async(), timeout=60.0)
        if result is None or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error('Trajectory execution failed')
            return False
        return True

    def open_gripper_at_start(self):
        """If we were told the gripper starts closed, open it now (before any move)."""
        if self.gripper_closed:
            self.get_logger().info('Gripper starts closed (gripper_starts_closed): opening it')
            if not self.set_gripper(False):
                self.get_logger().error('Could not open the gripper')

    def set_gripper(self, closed):
        """Open or close the gripper. /toggle_gripper flips it, so only call it when needed."""
        if self.gripper_closed == closed:
            return True
        res = self.wait_for(self.gripper_cli.call_async(Trigger.Request()))
        if res is None or not res.success:
            return False
        self.gripper_closed = closed
        return True

    def wait_for(self, future, timeout=30.0):
        """Block this thread until a future finishes (the spinning main thread completes it)."""
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                return None
            time.sleep(0.01)
        return future.result()

    # ------------------------------------------------------------------
    # From the original arm code
    # ------------------------------------------------------------------
    def tag_transform(self, marker_id):
        target_frame = 'base_link'
        source_frame = f'ar_marker_{marker_id}'
        try:
            transform = self.tf_buffer.lookup_transform(target_frame, source_frame, rclpy.time.Time())
            transform_time = rclpy.time.Time.from_msg(transform.header.stamp)
            age = (self.get_clock().now() - transform_time).nanoseconds / 1e9
            if age > 1.0:
                self.get_logger().info('Transform is stale', throttle_duration_sec=1.0)
                return None
            return transform
        except Exception:
            self.get_logger().info(f'Waiting for AR tag {marker_id}', throttle_duration_sec=1.0)
            return None

    def _switch_to_trajectory_controller(self):
        if not self.switch_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn('No controller_manager, assuming the trajectory controller is already active')
            return
        req = SwitchController.Request()
        req.activate_controllers = ['scaled_joint_trajectory_controller']
        req.deactivate_controllers = ['freedrive_mode_controller', 'forward_position_controller',
                                      'forward_velocity_controller']
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        future = self.switch_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None or not future.result().ok:
            self.get_logger().warn('Could not switch to scaled_joint_trajectory_controller')


def main(args=None):
    rclpy.init(args=args)
    node = BatterySwapNode()
    # The swap runs in its own thread because each move blocks for seconds; spinning here keeps
    # joint states, TF, /swap_request and the action/service replies coming in meanwhile.
    # Its own executor, because IKPlanner spins itself on rclpy's global one while it waits.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=node.run, daemon=True).start()
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.ik_planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
