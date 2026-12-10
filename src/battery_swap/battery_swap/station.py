"""Battery swap station: what every swap mode shares (the arm side of the TurtleBot battery hot-swap).

BatterySwapNode holds the parameters, the TurtleBot messages (/swap_request -> /swap_status), the rack and
tray bookkeeping, and the arm moves: pick, place, MoveIt moves, the gripper and the ArUco tag lookup.
Each swap mode is a subclass with its own swap(): swap_two_slot.py, swap_moving.py.
main.py picks one by swap_mode.

All positions are pack-TOP centers in base_link (m). The station keeps track of which bays and slots
hold packs, since it's the only thing moving them. Reset by hand: charged packs in the rack with one
bay empty, the TurtleBot's pack in slot 0 (or set rack_state / tray_state to match).
"""
import math
import queue
import signal
import threading
import time

import rclpy
import rclpy.time
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener

from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from nav_msgs.msg import Odometry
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
        # Defaults = the sim, with the printed packs and plates (12/7). Rack: the team's first plate lying flat on
        # the table, 2 pockets 70 mm apart (packs along the lane). Tray: the second plate on the TurtleBot, slots
        # 70 mm apart along the robot (packs lying across it), plate top 21.25 cm above the table
        bays = param('rack_bays', [-0.35, 0.335, -0.153, -0.35, 0.405, -0.153]).value
        slots = param('tray_slots', [0.028, 0.64, 0.0553, -0.042, 0.64, 0.0553]).value
        self.rack_bays = [bays[i:i + 3] for i in range(0, len(bays), 3)]
        self.tray_slots = [slots[i:i + 3] for i in range(0, len(slots), 3)]  # with the robot at station_x
        self.station_x = param('station_x', 0.65).value  # must match amr_driver's station_x

        # ---- What's where (the station updates these as it moves packs) ----
        self.rack = list(param('rack_state', ['charged', 'empty']).value)
        self.tray = list(param('tray_state', ['full', 'empty']).value)

        # ---- ArUco tag on the TurtleBot (its id; the camera's node publishes TF ar_marker_<id>) ----
        # DICT_5X5_250 id 2, 55 mm, flat on the robot's top deck on the arm side
        self.tag_id = param('tag_id', 2).value
        # Tag to each tray slot: slot = tag position + offset (base_link dx, dy per slot). Both modes use it.
        # Defaults = the sim: slot 0 is 43 mm ahead of the tag and slot 1 27 mm behind it, both 130 mm farther
        # from the arm
        offsets = param('tag_to_slots', [0.043, 0.13, -0.027, 0.13]).value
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
        # 90 = across it (y). The packs are 101.6 mm long, more than the gripper opens (50 mm), so the fingers
        # close across the 31.75 mm side, and the turn depends on which way the pack lies.
        # Rack: the packs lie along the lane -> -90. TurtleBot: across it -> -180 (= 180), not 0, because then
        # the wrist camera (13 cm from the fingers) is right above the ArUco tag on the arm side.
        # The signs matter: the last joint (wrist_3) only turns +-360 deg. From the tuck pose, -90 and -180
        # keep it in range; +90 and +180 would run it into its limit partway along the tray.
        self.grip_yaw = math.radians(param('grip_yaw', -90.0).value)
        self.tray_grip_yaw = math.radians(param('tray_grip_yaw', -180.0).value)
        self.swap_mode = param('swap_mode', 'two_slot').value  # 'two_slot' or 'moving' (see main.py)

        # ---- Camera on the wrist ----
        self.camera_offset = list(param('camera_offset', [0.025, 0.13]).value)  # camera vs flange, base_link, grip_yaw 0

        # ---- State shared with the callbacks ----
        self.joint_state = None
        self.odom_x = None
        # /toggle_gripper only flips the gripper and can't say which way it is, so we have to be told.
        # Set true if it's closed when the node starts: it then opens it before moving.
        self.gripper_closed = param('gripper_starts_closed', False).value
        self.held_depth = self.grasp_depth  # how deep the pack in the gripper was grabbed
        self.inbox = queue.Queue()  # TurtleBot messages; run() takes them out one at a time
        self.stage = ''  # what the swap is doing right now (named in the log if it fails)
        self.stopping = False  # Ctrl-C / launch exit: send the arm nothing new (see safe_stop)
        self.active_goal = None  # the trajectory the arm is executing now (cancelled on exit)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(String, '/swap_request', self.request_callback, 10)
        self.status_pub = self.create_publisher(String, '/swap_status', 10)
        # Where the packs are, for the dashboard: "rack=charged,empty;gripper=none;tray=full,empty", sent each
        # time a pack moves. Latched (transient local) so a dashboard started later still gets the last one.
        self.gripper_pack = 'none'  # 'charged' (from the rack), 'dead' (from the tray) or 'none'
        self.pack_pub = self.create_publisher(
            String, '/pack_state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_packs()

        self.exec_ac = ActionClient(
            self, FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )
        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')
        self.switch_cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        t0 = time.time()
        self.ik_planner = IKPlanner()  # waits for MoveIt's services
        t1 = time.time()
        self._switch_to_trajectory_controller()
        self.get_logger().info(f'Startup: MoveIt services after {t1 - t0:.1f} s, controller switch '
                               f'{time.time() - t1:.1f} s')

    # ------------------------------------------------------------------
    # Callbacks: only store what arrived. run() (its own thread) decides.
    # ------------------------------------------------------------------
    def joint_state_callback(self, msg: JointState):
        # The TurtleBot publishes /joint_states too (its wheels) when it's on the same domain.
        # Only keep the arm's, or we'd plan from the wheels.
        if 'shoulder_pan_joint' in msg.name:
            self.joint_state = msg

    def odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        # Stamped with when it ARRIVED here, not msg.header.stamp: the TurtleBot's clock (its own
        # computer) isn't synced with ours. Network delay is ~10-50 ms = under 3 mm at 5 cm/s.

    def request_callback(self, msg: String):
        self.inbox.put(msg.data)

    def say(self, text):
        """Tell the TurtleBot something on /swap_status (and log it)."""
        self.get_logger().info(f'-> {text}')
        self.status_pub.publish(String(data=text))

    # ------------------------------------------------------------------
    # Pack bookkeeping: every move of a pack goes through these, so /pack_state stays current
    # ------------------------------------------------------------------
    def set_rack(self, bay, state):
        """Rack bay `bay` is now 'charged' or 'empty'. Packs only leave the rack charged and only go into it
        from the gripper, so this also says what the gripper holds."""
        self.rack[bay] = state
        self.gripper_pack = 'charged' if state == 'empty' else 'none'
        self.publish_packs()

    def set_tray(self, slot, state):
        """Tray slot `slot` is now 'full' or 'empty'. The arm only puts charged packs on the tray and only
        takes dead ones off, so this also says what the gripper holds."""
        self.tray[slot] = state
        self.gripper_pack = 'none' if state == 'full' else 'dead'
        self.publish_packs()

    def publish_packs(self):
        self.pack_pub.publish(String(data=f"rack={','.join(self.rack)};gripper={self.gripper_pack};"
                                          f"tray={','.join(self.tray)}"))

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
        start = time.time()
        while self.joint_state is None and rclpy.ok():
            if time.time() - start > 3.0:
                self.get_logger().warn('Startup: still no arm /joint_states (is the UR driver running, with the '
                                       'External Control program playing on the pendant?)', throttle_duration_sec=5.0)
            time.sleep(0.1)
        self.get_logger().info(f'Startup: joint states after {time.time() - start:.1f} s')
        while not self.gripper_cli.wait_for_service(timeout_sec=5.0) and rclpy.ok():
            self.get_logger().warn('Startup: still no /toggle_gripper service (is the gripper node running?)')
        self.get_logger().info(f'Startup: /toggle_gripper after {time.time() - start:.1f} s, tucking')
        self.open_gripper_at_start()
        if not self.go_tuck():
            self.get_logger().warn('Could not reach the tuck pose; continuing anyway')
        while rclpy.ok():
            self.get_logger().info(f'Waiting for a swap request (rack {self.rack}, tray {self.tray})')
            if not self.wait_for_message('REQUEST'):
                return
            if not self.swap():
                held = 'HOLDING A PACK' if self.gripper_closed else 'gripper open'
                self.get_logger().error(
                    f'SWAP FAILED while: {self.stage} ({held}; rack {self.rack}, tray {self.tray}). '
                    'Why: the error just above. Telling the TurtleBot FAILED and tucking.')
                self.say('FAILED')
                if not self.go_tuck():
                    self.get_logger().error('Could not reach the tuck pose either')

    def swap(self):
        """One swap, the way this mode does it. True once the TurtleBot has its charged pack."""
        raise NotImplementedError('use one of the swap_* classes (main.py picks it by swap_mode)')

    def now(self):
        """Seconds on the node's clock (the one /odom arrival times are on)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def camera_offset_now(self, yaw=None):
        """Where the camera is from the flange (base_link x, y) with the gripper turned yaw (default grip_yaw)."""
        yaw = self.grip_yaw if yaw is None else yaw
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy = self.camera_offset
        return c * ox - s * oy, s * ox + c * oy

    def put_back(self, bay):
        """The swap is off before it started: return the charged pack to its bay."""
        x, y, top = self.rack_bays[bay]
        failed_at = self.stage  # keep what failed for the summary, not the putting back
        if self.place(x, y, top, 'charged pack back into bay %d' % bay):
            self.set_rack(bay, 'charged')
            self.stage = failed_at
        else:
            self.get_logger().error(f'Could not put the charged pack back into bay {bay}: reset the packs by hand '
                                    'and restart (or set rack_state / tray_state)')
        return False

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

    def pick(self, x, y, top, what='pack', height=None, yaw=None):
        """Pick something whose top is at (x, y, top). height defaults to pack_height, yaw to grip_yaw."""
        D = self.grab_depth(self.pack_height if height is None else height)
        if D is None:
            return False
        self.held_depth = D  # place() lowers it back down by the same amount
        F, H = self.fingertip_length, self.hover
        return self.steps(f'pick {what}', [
            ('open gripper', lambda: self.set_gripper(False)),
            ('move above', lambda: self.move_to(x, y, top + H + F, yaw)),
            ('descend', lambda: self.move_line(x, y, top - D + F, yaw)),
            ('close gripper', lambda: self.set_gripper(True)),
            ('lift', lambda: self.move_line(x, y, top + H + F, yaw)),
        ])

    def place(self, x, y, top, what='pack', yaw=None):
        """Put what's in the gripper down with its top at (x, y, top). yaw defaults to grip_yaw."""
        F, H, D = self.fingertip_length, self.hover, self.held_depth
        return self.steps(f'place {what}', [
            ('move above', lambda: self.move_to(x, y, top + H + F, yaw)),
            ('lower', lambda: self.move_line(x, y, top + self.release_gap - D + F, yaw)),
            ('open gripper', lambda: self.set_gripper(False)),
            ('lift', lambda: self.move_line(x, y, top + H + F, yaw)),
        ])

    def steps(self, name, named_steps):
        self.get_logger().info(name)
        for step_name, step in named_steps:
            self.stage = f'{name}: {step_name}'
            if not step():
                self.get_logger().error(f'{name}: failed to {step_name}')
                return False
        return True

    # ------------------------------------------------------------------
    # Arm motion (blocking; called from run()'s thread while main() spins the node)
    # ------------------------------------------------------------------
    @staticmethod
    def down_quat(yaw):
        """Flange orientation (x, y, z, w): tool pointing straight down, turned yaw (rad) about vertical."""
        return (-math.sin(yaw / 2), math.cos(yaw / 2), 0.0, 0.0)

    def move_to(self, x, y, z, yaw=None):
        """Plan and execute a collision-free move of the flange to (x, y, z), tool pointing down and
        turned yaw (default grip_yaw)."""
        quat = self.down_quat(self.grip_yaw if yaw is None else yaw)
        for attempt in range(self.attempts):
            target = self.ik_planner.compute_ik(self.joint_state, x, y, z, *quat)
            if target is not None:
                traj = self.ik_planner.plan_to_joints(target, self.velocity_scaling)
                if traj is not None and self.execute(traj.joint_trajectory):
                    return True
            self.get_logger().warn(f'Move to ({x:.3f}, {y:.3f}, {z:.3f}) failed (attempt {attempt + 1})')
        self.get_logger().error(f'Could not move to ({x:.3f}, {y:.3f}, {z:.3f}) in {self.attempts} tries: no IK '
                                'solution (out of reach / in collision) or no plan, see the errors above')
        return False

    def move_line(self, x, y, z, yaw=None):
        """Move the flange in a straight line to (x, y, z): for going down to and up from a pack."""
        quat = self.down_quat(self.grip_yaw if yaw is None else yaw)
        traj = self.ik_planner.plan_line(self.joint_state, x, y, z, *quat)
        if traj is None:
            self.get_logger().error(f'No straight line to ({x:.3f}, {y:.3f}, {z:.3f}): blocked or out of reach')
            return False
        return self.execute(self.slow_down(traj, self.velocity_scaling))

    @staticmethod
    def slow_down(traj, scale):
        """The same path at `scale` of its speed (MoveIt times straight lines at full speed): times / scale,
        velocities * scale, accelerations * scale^2."""
        if not 0.0 < scale < 1.0:
            return traj
        for p in traj.points:
            t = (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9) / scale
            p.time_from_start.sec, p.time_from_start.nanosec = int(t), int((t % 1.0) * 1e9)
            p.velocities = [v * scale for v in p.velocities]
            p.accelerations = [a * scale * scale for a in p.accelerations]
        return traj

    def go_tuck(self):
        tuck = JointState(name=JOINTS, position=TUCK)
        for _ in range(self.attempts):
            traj = self.ik_planner.plan_to_joints(tuck, self.velocity_scaling)
            if traj is not None and self.execute(traj.joint_trajectory):
                return True
        return False

    def execute(self, joint_traj):
        """Send a trajectory to the controller and wait until it finishes."""
        if self.stopping:
            return False
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Controller action server not available')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj
        handle = self.wait_for(self.exec_ac.send_goal_async(goal))
        if handle is None or not handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            return False
        self.active_goal = handle
        if self.stopping:  # Ctrl-C came while it was being sent
            handle.cancel_goal_async()
            return False
        result = self.wait_for(handle.get_result_async(), timeout=60.0)
        self.active_goal = None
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
                self.get_logger().warn(f'{source_frame} last seen {age:.1f} s ago: the camera has lost the tag',
                                       throttle_duration_sec=1.0)
                return None
            return transform
        except Exception as ex:
            self.get_logger().warn(f'No TF {target_frame} -> {source_frame}: {ex}', throttle_duration_sec=1.0)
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


    def safe_stop(self):
        """Ctrl-C / launch exit: leave the arm still. Sends what's needed and returns the futures to wait for
        (run_node spins until they're done). Here: cancel the trajectory the arm is executing (the controller would
        otherwise finish it with nobody watching); the moving swap also zeroes the velocity controller."""
        self.stopping = True
        handle = self.active_goal
        return [] if handle is None else [handle.cancel_goal_async()]


def stop_on_sigterm():
    """SIGTERM (what launch sends if SIGINT didn't stop a node in time) -> KeyboardInterrupt, so the stopping
    code runs instead of the process just ending."""
    def handler(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, handler)


def run_node(node):
    """Spin `node` and run its swap loop in a thread until Ctrl-C, then leave the arm still (safe_stop).
    rclpy must be started with signal_handler_options=SignalHandlerOptions.NO (main.py), so Ctrl-C reaches us
    as a KeyboardInterrupt while ROS still works, and the stop commands can still go out."""
    # The swap runs in its own thread because each move blocks for seconds; spinning here keeps
    # joint states, TF, /swap_request and the action/service replies coming in meanwhile.
    # Its own executor, because IKPlanner spins itself on rclpy's global one while it waits.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=node.run, daemon=True).start()
    stop_on_sigterm()
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)  # short waits, so Ctrl-C is handled right away
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.get_logger().warn('Stopping: leaving the arm still')
            try:
                deadline = time.time() + 3.0
                for future in node.safe_stop():
                    executor.spin_until_future_complete(future, timeout_sec=max(0.0, deadline - time.time()))
                time.sleep(0.2)  # let the last messages go out
            except (Exception, KeyboardInterrupt) as ex:  # a second Ctrl-C, or ROS going down under us
                node.get_logger().error(f'Could not finish stopping the arm: {ex}')
        node.ik_planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
