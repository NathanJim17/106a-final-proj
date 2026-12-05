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

All positions are pack-TOP centers in base_link (m). The station keeps track of which bays and slots
hold packs, since it's the only thing moving them. Reset by hand: charged packs in the rack with one
bay empty, the TurtleBot's pack in slot 0 (or set rack_state / tray_state to match).
"""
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

from control_msgs.action import FollowJointTrajectory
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
        # Defaults = the lab cell as measured 12/3 (same as the sim)
        bays = param('rack_bays', [-0.25, 0.36, -0.13, -0.35, 0.36, -0.13, -0.45, 0.36, -0.13]).value
        slots = param('tray_slots', [-0.032, 0.635, 0.071, -0.032, 0.565, 0.071]).value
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
        self.pack_height = param('pack_height', 0.04).value  # battery pack height (sim: 4 cm cubes)
        self.hover = param('hover', 0.10).value  # approach height above a pack's top
        self.release_gap = param('release_gap', 0.003).value  # let go this far above the seat
        self.velocity_scaling = param('velocity_scaling', 0.3).value  # fraction of max joint speed
        self.attempts = param('plan_attempts', 3).value  # MoveIt sometimes fails at random: retry
        self.stop_timeout = param('stop_timeout', 120.0).value  # s to wait for STOPPED after READY

        # ---- one_spot mode: find the pack on the TurtleBot with the camera ----
        self.swap_mode = param('swap_mode', 'two_slot').value  # 'two_slot' or 'one_spot'
        # Where to point the camera after STOPPED: base_link (x, y) of the pack's usual spot.
        # Empty = the middle of tray_slots.
        self.look_at = list(param('look_at', [0.0]).value)
        self.look_height = param('look_height', 0.30).value  # flange this high above the pack's top
        self.camera_offset = list(param('camera_offset', [0.025, 0.13]).value)  # camera vs flange, base_link
        self.robot_readings = []  # recent (x, y, top) of the pack on the TurtleBot
        self.create_subscription(PointStamped, param('tray_pose_topic', '/tray_cube_pose').value,
                                 self.robot_pack_callback, 10)

        # ---- State shared with the callbacks ----
        self.joint_state = None
        self.odom_x = None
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

    def odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x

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
            swap = self.swap_one_spot if self.swap_mode == 'one_spot' else self.swap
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
        # Flange so the camera (camera_offset from the flange) is right above the spot
        if not self.move_to(lx - self.camera_offset[0], ly - self.camera_offset[1],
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
            target = self.ik_planner.compute_ik(self.joint_state, x, y, z)
            if target is not None:
                traj = self.ik_planner.plan_to_joints(target, self.velocity_scaling)
                if traj is not None and self.execute(traj.joint_trajectory):
                    return True
            self.get_logger().warn(f'Move to ({x:.3f}, {y:.3f}, {z:.3f}) failed (attempt {attempt + 1})')
        return False

    def move_line(self, x, y, z):
        """Move the flange in a straight line to (x, y, z): for going down to and up from a pack."""
        traj = self.ik_planner.plan_line(self.joint_state, x, y, z)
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
