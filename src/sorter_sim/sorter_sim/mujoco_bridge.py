# Bridge is a ROS Node that translates between ROS and MuJoCo

# MuJoCo arrays                        ROS messages
# data.qpos (joint angles)  ──read──▶  /joint_states topic   
# data.ctrl (motor targets) ◀─write──  arm/gripper commands 

"""MuJoCo <-> ROS 2 bridge: runs the simulation and publishes the arm's joint states."""
import os
import threading
import time

import mujoco
import mujoco.viewer 
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import Trigger
from geometry_msgs.msg import PointStamped, Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

# UR Joint Names
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Starting Pose (Radians): the lab tuck pose (from lab 3 validate_trajectory.py), gripper down, camera facing out
HOME = [4.7296, -1.8401, -1.4291, -1.4021, 1.5817, -3.1329]

# Gripper: the Hand-E's single actuator takes 0 (fully open) to 255 (fully closed)
GRIPPER_ACTUATOR = "gripper_fingers_actuator"
GRIPPER_OPEN = 0.0
TAG_ID = 2  # same as battery_swap's tag_id (the real tag: DICT_5X5_250 id 2)
GRIPPER_CLOSED = 255.0
GRIPPER_SETTLE_SEC = 1.0  # how long the fingers take to finish moving

# A trajectory counts as finished once every arm joint moves slower than this (rad/s)
SETTLED_SPEED = 0.02
SETTLE_TIMEOUT_SEC = 2.0  # give up waiting to settle after this much sim time

# TurtleBot: velocity commands older than this are treated as "stop" (safety if the driver dies)
CMD_VEL_TIMEOUT_SEC = 0.5
TB_MAX_SPEED = 0.22  # m/s, real TurtleBot3 Burger limits
TB_MAX_TURN = 2.84   # rad/s

DEFAULT_SCENE = os.path.expanduser(
    "~/ros2_ws/src/sorter_sim/models/universal_robots_ur5e/sorter_scene.xml")

class MujocoBridge(Node):
    def __init__(self):
        super().__init__("mujoco_bridge")
        scene = self.declare_parameter("scene", DEFAULT_SCENE).value # Create ROS param for the scene
        self.model = mujoco.MjModel.from_xml_path(scene)
        self.data = mujoco.MjData(self.model) # Create MuJoCo data structure, stores changing state of world (joint angles, velocities, etc.)

        # Lock to protect MuJoCo data from concurrent access from physics loop and ROS callbacks
        self.lock = threading.Lock() # One thread steps physics (write to self.data), while ROS callbacks read from it

        # Where each joint's angle lives in data.qpos, and which motor drives it
        # data.qpos: joint angles
        # data.qvel: joint velocities
        # data.ctrl: command currently sent to each motor
        # data.time simulated time, in seconds

        # Where each joint's angle lives and which motor drives it
        self.qpos_idx = [self.model.joint(j).qposadr[0] for j in JOINTS]
        self.qvel_idx = [self.model.joint(j).dofadr[0] for j in JOINTS]  # where each joint's speed lives in data.qvel
        self.act_idx = [self.model.actuator(j.replace("_joint", "")).id for j in JOINTS]
        # kd/kp of each arm motor: how far ahead to aim so a moving joint doesn't lag
        self.lead = [-self.model.actuator_biasprm[a][2] / self.model.actuator_gainprm[a][0] for a in self.act_idx]
        # The arm's joints, for gravity compensation (a real UR holds its pose without sagging)
        self.arm_dofs = [self.model.joint(j).dofadr[0] for j in JOINTS]

        # Start at the home pose and tell motors to hold it
        self.data.qpos[self.qpos_idx] = HOME
        self.data.ctrl[self.act_idx] = HOME
        mujoco.mj_forward(self.model, self.data) # Forward pass to initialize the simulation state

        # Callbacks in this group may run at the same time (With a MultiThreadedExecutor)
        self.callback_group = ReentrantCallbackGroup() # Includes the joint state timer and trajectory action server

        # Publish the joint states to ROS at 100 Hz
        self.joint_publisher = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(0.01, self.publish_joint_states, callback_group=self.callback_group)
        self.get_logger().info(f"Loaded {scene}")

        # Create an action server for following joint trajectories w/ same name so MoveIt can't tell the difference
        self.trajectory_server = ActionServer(
            self, 
            FollowJointTrajectory,
            "scaled_joint_trajectory_controller/follow_joint_trajectory", # Same action name as the real controller
            execute_callback=self.execute_trajectory,
            goal_callback=self.on_goal,
            cancel_callback=lambda goal_handle: CancelResponse.ACCEPT,
            callback_group=self.callback_group
        )

        # Gripper: same service as the lab's real gripper (/toggle_gripper, std_srvs/Trigger)
        self.gripper_act = self.model.actuator(GRIPPER_ACTUATOR).id
        self.gripper_closed = False
        self.data.ctrl[self.gripper_act] = GRIPPER_OPEN
        self.create_service(Trigger, "toggle_gripper", self.toggle_gripper, callback_group=self.callback_group)

        # Ground-truth "perception": the sim knows where every block is, so it publishes the
        # pick target on /cube_pose, the same topic and type as the real perception node
        self.block_ids = [i for i in range(self.model.nbody) if self.model.body(i).name.startswith("block_")]
        table = self.model.geom("table")
        self.table_top_z = float(table.pos[2] + table.size[2])
        self.cube_pose_publisher = self.create_publisher(PointStamped, "cube_pose", 10)
        self.create_timer(0.1, self.publish_cube_pose, callback_group=self.callback_group)  # 10 Hz

        # TurtleBot: same interface as a real TurtleBot3 (/cmd_vel in, /odom out)
        self.tb_qpos = [self.model.joint(j).qposadr[0] for j in ("tb_x", "tb_y", "tb_yaw")]
        self.tb_qvel = [self.model.joint(j).dofadr[0] for j in ("tb_x", "tb_y", "tb_yaw")]
        self.tb_act = [self.model.actuator(a).id for a in ("tb_vx", "tb_vy", "tb_wz")]
        self.cmd_v = 0.0         # commanded forward speed (m/s)
        self.cmd_w = 0.0         # commanded turn rate (rad/s)
        self.cmd_time = None     # sim time of the last command
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10, callback_group=self.callback_group)
        self.odom_publisher = self.create_publisher(Odometry, "odom", 10)
        self.create_timer(1 / 30, self.publish_odom, callback_group=self.callback_group)  # 30 Hz

        # Stand-in for the wrist camera + a block_detector set to the TurtleBot's plate: the top center of
        # the pack on the plate nearest the arm, on /tray_cube_pose (base_link, like the real detector).
        # The real camera only sees it while it's in view; this one always does.
        self.pack_ids = [i for i in range(self.model.nbody) if self.model.body(i).name.startswith("pack_")]
        self.plate_geom = self.model.geom("tb_plate").id
        self.tray_pose_publisher = self.create_publisher(PointStamped, "tray_cube_pose", 10)
        self.create_timer(1 / 15, self.publish_tray_pose, callback_group=self.callback_group)

        # Stand-in for the camera seeing the ArUco tag on the TurtleBot: TF base_link -> ar_marker_4 at the
        # tag's center (flat on the top deck, arm side). Unlike the pack, the tag can't slide.
        self.tag_site = self.model.site("tb_tag").id
        self.tag_broadcaster = TransformBroadcaster(self)
        self.create_timer(1 / 15, self.publish_tray_tag, callback_group=self.callback_group)

    def on_cmd_vel(self, msg):
        """Store the latest drive command. A differential drive only uses linear.x and angular.z."""
        with self.lock:
            self.cmd_v = float(np.clip(msg.linear.x, -TB_MAX_SPEED, TB_MAX_SPEED))
            self.cmd_w = float(np.clip(msg.angular.z, -TB_MAX_TURN, TB_MAX_TURN))
            self.cmd_time = self.data.time

    def drive_turtlebot(self):
        """Turn the robot-frame command into world-frame joint speeds. Call every physics step, under the lock."""
        if self.cmd_time is None or self.data.time - self.cmd_time > CMD_VEL_TIMEOUT_SEC:
            v, w = 0.0, 0.0
        else:
            v, w = self.cmd_v, self.cmd_w
        yaw = self.data.qpos[self.tb_qpos[2]]
        self.data.ctrl[self.tb_act] = [v * np.cos(yaw), v * np.sin(yaw), w]

    def publish_odom(self):
        """Publish the TurtleBot's pose and speed relative to where it started, like the real /odom."""
        with self.lock:
            x, y, yaw = (float(self.data.qpos[i]) for i in self.tb_qpos)
            vx, vy, wz = (float(self.data.qvel[i]) for i in self.tb_qvel)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_footprint"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = float(np.sin(yaw / 2))
        msg.pose.pose.orientation.w = float(np.cos(yaw / 2))
        # Twist is in the robot's own frame: forward speed and turn rate
        msg.twist.twist.linear.x = float(vx * np.cos(yaw) + vy * np.sin(yaw))
        msg.twist.twist.angular.z = wz
        self.odom_publisher.publish(msg)

    def publish_cube_pose(self):
        """Publish the top-face center of the block on the table nearest the robot, in base_link."""
        with self.lock:
            centers = [self.data.xpos[b].copy() for b in self.block_ids]
        half = float(self.model.geom_size[self.model.body_geomadr[self.block_ids[0]]][2])
        # Only blocks resting on the table: not held by the gripper, not dropped elsewhere
        on_table = [c for c in centers if abs(c[2] - (self.table_top_z + half)) < 0.01]
        if not on_table:
            return
        target = min(on_table, key=lambda c: np.hypot(c[0], c[1]))
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        # MuJoCo world = UR "base" frame = base_link turned 180 deg about z: flip x and y
        msg.point.x = float(-target[0])
        msg.point.y = float(-target[1])
        msg.point.z = float(target[2] + half)  # top face, like the camera sees it
        self.cube_pose_publisher.publish(msg)


    def publish_tray_pose(self):
        """The pack sitting on the TurtleBot's plate (nearest the arm, if two) -> /tray_cube_pose."""
        with self.lock:
            center = self.data.geom_xpos[self.plate_geom].copy()
            turn = self.data.geom_xmat[self.plate_geom].reshape(3, 3).copy()
            half = self.model.geom_size[self.plate_geom].copy()
            packs = [(self.data.xpos[b].copy(), float(self.model.geom_size[self.model.body_geomadr[b]][2]))
                     for b in self.pack_ids]
        on_plate = []
        for pos, half_height in packs:
            local = turn.T @ (pos - center)  # in the plate's own frame
            if abs(local[0]) <= half[0] and abs(local[1]) <= half[1] and 0.0 < local[2] < 0.05:
                on_plate.append((-pos[0], -pos[1], pos[2] + half_height))  # world -> base_link, pack top
        if not on_plate:
            return
        x, y, top = min(on_plate, key=lambda p: p[1])  # nearest the arm = smallest base_link y
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.point.x, msg.point.y, msg.point.z = float(x), float(y), float(top)
        self.tray_pose_publisher.publish(msg)

    def publish_tray_tag(self):
        """Stand-in for the camera seeing the ArUco tag on the TurtleBot: TF base_link -> ar_marker_<TAG_ID>.
        Position only (identity rotation): battery_swap only reads the translation."""
        with self.lock:
            pos = self.data.site_xpos[self.tag_site].copy()
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.child_frame_id = f"ar_marker_{TAG_ID}"
        t.transform.translation.x = float(-pos[0])  # world -> base_link: flip x and y
        t.transform.translation.y = float(-pos[1])
        t.transform.translation.z = float(pos[2])
        t.transform.rotation.w = 1.0
        self.tag_broadcaster.sendTransform(t)

    def sim_time(self):
        """Seconds of simulated time so far (MuJoCo's clock, not the wall clock)."""
        with self.lock:
            return float(self.data.time)

    def wait_sim(self, seconds):
        """Sleep until `seconds` of SIMULATED time have passed."""
        start = self.sim_time()
        while self.sim_time() - start < seconds:
            time.sleep(0.005)

    def toggle_gripper(self, request, response):
        """Open the gripper if it's closed, close it if it's open."""
        with self.lock:
            self.gripper_closed = not self.gripper_closed
            self.data.ctrl[self.gripper_act] = GRIPPER_CLOSED if self.gripper_closed else GRIPPER_OPEN
        self.wait_sim(GRIPPER_SETTLE_SEC)  # answer once the fingers have finished moving (sim time)
        state = "closed" if self.gripper_closed else "opened"
        self.get_logger().info(f"Gripper {state}")
        response.success = True
        response.message = f"Gripper {state}"
        return response

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS 
        with self.lock:
            msg.position = [float(self.data.qpos[i]) for i in self.qpos_idx]
        self.joint_publisher.publish(msg)

    def on_goal(self, goal):
        """Accept a trajectory only if it moves exactly our six arm joints."""
        traj = goal.trajectory
        if sorted(traj.joint_names) != sorted(JOINTS) or not traj.points:
            self.get_logger().error(f"Rejected Trajectory - Unsupported joint names or empty trajectory: {traj.joint_names}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute_trajectory(self, goal_handle):
        """Play the trajectory into the motors in real time. A newer goal replaces this one (like the real
        controller): the moving swap sends a short one every cycle."""
        self.active_goal = goal_handle
        traj = goal_handle.request.trajectory
        # The goal may list joints in a different order so we reorder to match JOINTS
        order = [traj.joint_names.index(joint) for joint in JOINTS] # Map each joint in JOINTS to its index in the trajectory
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
        targets = [[p.positions[i] for i in order] for p in traj.points]
        # Joint speeds along the path: from the trajectory if it has them, else from the positions
        if all(len(p.velocities) == len(JOINTS) for p in traj.points):
            speeds = [[p.velocities[i] for i in order] for p in traj.points]
        else:
            speeds = None

        # Start from the current joint positions unless the trajectory already starts at t = 0
        if times[0] > 0.0:
            with self.lock:
                now = [float(self.data.qpos[i]) for i in self.qpos_idx]
                # ...and the current joint speeds: the moving swap replaces its trajectory every 50 ms, and starting
                # each one from a standstill held the arm to ~22% of the commanded speed (like ros2_control, keep going)
                now_speed = [float(self.data.qvel[i]) for i in self.qvel_idx]
            times.insert(0, 0.0)
            targets.insert(0, now)
            if speeds is not None:
                speeds.insert(0, now_speed)
        targets = np.array(targets) # shape: (num_points, 6)
        speeds = np.gradient(targets, times, axis=0) if speeds is None and len(times) > 1 else (
            np.zeros_like(targets) if speeds is None else np.array(speeds))
        self.get_logger().info(f"Executing trajectory with {len(times)} points over {times[-1]:.2f} seconds")

        result = FollowJointTrajectory.Result()
        # Like ros2_control: a trajectory stamped in the future starts at that time (holding still till
        # then), so a timed move isn't late by however long the goal took to arrive. Stamp 0 = start now.
        stamp = traj.header.stamp.sec + traj.header.stamp.nanosec * 1e-9
        wait = stamp - self.get_clock().now().nanoseconds * 1e-9 if stamp > 0 else 0.0
        start = self.sim_time() + max(0.0, wait)
        while (t := max(0.0, self.sim_time() - start)) < times[-1]:
            if self.active_goal is not goal_handle:
                goal_handle.abort()  # replaced by a newer trajectory, which takes over the motors
                return result
            # Stop the trajectory if the goal has been canceled
            if goal_handle.is_cancel_requested:
                with self.lock:
                    self.data.ctrl[self.act_idx] = self.data.qpos[self.qpos_idx]
                goal_handle.canceled()
                return result 

            # Linearly interpolate between the two points around time t, joint by joint
            # The motors push back on any joint speed (bias -kd*qdot), so a moving arm would trail its
            # target by kd/kp (0.2 s). A real UR follows the trajectory's speeds too: add kd/kp * speed.
            command = [np.interp(t, times, targets[:, i]) + self.lead[i] * np.interp(t, times, speeds[:, i])
                       for i in range(len(JOINTS))]
            with self.lock:
                self.data.ctrl[self.act_idx] = command
            time.sleep(0.005)

        with self.lock:
            self.data.ctrl[self.act_idx] = targets[-1]
        # Like a real controller: report success only once the arm has actually stopped moving
        settle_start = self.sim_time()
        while self.sim_time() - settle_start < SETTLE_TIMEOUT_SEC:
            with self.lock:
                moving = np.abs(self.data.qvel[self.qvel_idx]).max()
            if moving < SETTLED_SPEED:
                break
            time.sleep(0.005)
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

    def run(self):
        """Step the physics in real time and draw ~60 fps. When behind, it catches up with several steps
        (the moving swap times the arm by the wall clock, so the sim has to keep up)."""
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            start, sim_start = time.time(), self.data.time
            while viewer.is_running() and rclpy.ok():
                target = sim_start + (time.time() - start)
                with self.lock:
                    steps = 0
                    while self.data.time < target and steps < 100:
                        self.drive_turtlebot()
                        # Gravity compensation: the motors only fix position errors (a real UR's controller
                        # cancels the arm's weight; without this the sim arm sags several mm)
                        self.data.qfrc_applied[self.arm_dofs] = self.data.qfrc_bias[self.arm_dofs]
                        mujoco.mj_step(self.model, self.data)  # Advance the simulation by one timestep
                        steps += 1
                    viewer.sync()
                time.sleep(1 / 60)

def main():
    # Several threads, so a long trajectory can be executed while the simulation runs and wont block joint state timer  
    #     Main thread         run(): mj_step + viewer.sync, under the lock
    #     Executor thread     executor.spin(): waits for events, hands callbacks to the pool
    #     Pool threads        publish_joint_states every 10 ms      ┐ can run at the same time
    #                         execute_trajectory (seconds long)     ┘ (reentrant group)
    rclpy.init()
    node = MujocoBridge()
    executor = MultiThreadedExecutor() # Use multiple threads to handle ROS callbacks concurrently
    executor.add_node(node) 
    threading.Thread(target=executor.spin, daemon=True).start() 
    try:
        node.run() 
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown() # Stop the executor thread
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()