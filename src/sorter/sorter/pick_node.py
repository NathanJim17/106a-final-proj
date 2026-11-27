"""Stop-and-pick: wait for a block on /cube_pose, pick it up, drop it in the bin, repeat."""
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped, Pose
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionIK
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
TUCK = [4.7296, -1.8401, -1.4291, -1.4021, 1.5817, -3.1329]  # lab tuck pose
GROUP = "ur_manipulator"   # MoveIt's name for the arm's six joints
TOOL_LINK = "wrist_3_link"  # the link we place: the flange, z-axis pointing out of the tool
DOWN = (0.0, 1.0, 0.0, 0.0)  # quaternion (x, y, z, w): tool pointing straight down

class PickNode(Node):
    def __init__(self):
        super().__init__("pick_node")
        # Geometry (sim defaults; override for the lab gripper with --ros-args -p name:=value)
        self.fingertip_length = self.declare_parameter("fingertip_length", 0.16).value  # flange -> fingertips
        self.block_size = self.declare_parameter("block_size", 0.04).value
        self.grasp_depth = self.declare_parameter("grasp_depth", 0.03).value  # fingertips this far below the block top
        self.hover = self.declare_parameter("hover", 0.10).value  # pre-grasp height above the block top
        self.drop_point = self.declare_parameter("drop_point", [-0.45, 0.55, -0.05]).value  # fingertips, base_link

        self.callback_group = ReentrantCallbackGroup()
        self.joint_state = None
        self.cube_readings = [] # recent /cube_pose points, newest last
        
        self.create_subscription(PointStamped, "cube_pose", self.on_cube_pose, 10, callback_group=self.callback_group)
        self.create_subscription(JointState, "joint_states", self.on_joint_state, 10, callback_group=self.callback_group)

        self.ik_client = self.create_client(GetPositionIK, "compute_ik", callback_group=self.callback_group)
        self.plan_client = self.create_client(GetMotionPlan, "plan_kinematic_path", callback_group=self.callback_group)
        self.line_client = self.create_client(GetCartesianPath, "compute_cartesian_path", callback_group=self.callback_group)
        self.gripper_client = self.create_client(Trigger, "toggle_gripper", callback_group=self.callback_group)
        self.arm_client = ActionClient(self, FollowJointTrajectory, "scaled_joint_trajectory_controller/follow_joint_trajectory", callback_group=self.callback_group)

        self.gripper_closed = False # Gripper state 

    def on_joint_state(self, msg):
        self.joint_state = msg

    def on_cube_pose(self, msg):
        self.cube_readings.append(np.array([msg.point.x, msg.point.y, msg.point.z]))
        self.cube_readings = self.cube_readings[-5:]

    def wait_for(self, future, timeout=30.0):
        """Block this thread until a service/action future finishes (the executor runs it elsewhere)."""
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                return None
            time.sleep(0.01)
        return future.result()

    def wait_for_block(self, tolerance=0.005):
        """Wait until the last 5 block readings agree within `tolerance`, then return their average."""
        self.cube_readings = []  # ignore anything seen while the arm was moving
        self.get_logger().info("Waiting for a block...")
        while rclpy.ok():
            r = list(self.cube_readings)
            if len(r) == 5 and np.ptp(np.array(r), axis=0).max() < tolerance:
                return np.mean(r, axis=0)
            time.sleep(0.05)

    def ik(self, x, y, z):
        """Joint angles that put the flange at (x, y, z) in base_link, pointing down. None if unreachable."""
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP
        req.ik_request.ik_link_name = TOOL_LINK
        req.ik_request.avoid_collisions = True
        req.ik_request.robot_state.joint_state = self.joint_state  # start the search from where we are
        req.ik_request.robot_state.is_diff = True  # keep the attached gripper box in the collision check
        req.ik_request.pose_stamped.header.frame_id = "base_link"

        p = req.ik_request.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = DOWN
        
        res = self.wait_for(self.ik_client.call_async(req))
        if res is None or res.error_code.val != res.error_code.SUCCESS:
            return None
        
        named = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [named[j] for j in JOINTS]

    def plan_to(self, joint_goal):
        """A collision-free trajectory from the current pose to `joint_goal` (MoveIt picks the path)."""
        req = GetMotionPlan.Request()
        mpr = req.motion_plan_request
        mpr.group_name = GROUP
        mpr.start_state.is_diff = True  # start from the robot's current state
        mpr.allowed_planning_time = 5.0
        mpr.num_planning_attempts = 3
        mpr.max_velocity_scaling_factor = 0.3
        mpr.max_acceleration_scaling_factor = 0.3
        goal = Constraints()
        for name, pos in zip(JOINTS, joint_goal):
            goal.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(pos), tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        mpr.goal_constraints.append(goal)
        res = self.wait_for(self.plan_client.call_async(req))
        if res is None or res.motion_plan_response.error_code.val != 1:
            return None
        return res.motion_plan_response.trajectory.joint_trajectory

    def line_to(self, x, y, z):
        """A straight-line trajectory for the flange to (x, y, z), pointing down. None if blocked."""
        req = GetCartesianPath.Request()
        req.header.frame_id = "base_link"
        req.group_name = GROUP
        req.link_name = TOOL_LINK
        req.start_state.joint_state = self.joint_state
        req.start_state.is_diff = True
        target = Pose()
        target.position.x, target.position.y, target.position.z = float(x), float(y), float(z)
        target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w = DOWN
        req.waypoints = [target]
        req.max_step = 0.01  # check the line every 1 cm
        req.avoid_collisions = True
        res = self.wait_for(self.line_client.call_async(req))
        if res is None or res.fraction < 0.99:
            return None
        return res.solution.joint_trajectory

    def execute(self, trajectory):
        """Send a trajectory to the arm's controller and wait until it finishes."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        self.arm_client.wait_for_server()
        handle = self.wait_for(self.arm_client.send_goal_async(goal))
        if handle is None or not handle.accepted:
            return False
        result = self.wait_for(handle.get_result_async(), timeout=60.0)
        return result is not None and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def move_to(self, x, y, z):
        """Plan and execute a collision-free move of the flange to (x, y, z)."""
        q = self.ik(x, y, z)
        traj = self.plan_to(q) if q is not None else None
        return traj is not None and self.execute(traj)

    def move_line(self, x, y, z):
        """Move the flange in a straight line to (x, y, z)."""
        traj = self.line_to(x, y, z)
        return traj is not None and self.execute(traj)

    def set_gripper(self, closed):
        """Open or close the gripper (by toggling only when needed)."""
        if self.gripper_closed == closed:
            return True
        res = self.wait_for(self.gripper_client.call_async(Trigger.Request()))
        if res is None or not res.success:
            return False
        self.gripper_closed = closed
        return True

    def go_tuck(self):
        traj = self.plan_to(TUCK)
        return traj is not None and self.execute(traj)

    def pick_and_drop(self, top):
        """Pick the block whose top-face center is `top`, then drop it in the bin."""
        x, y, z_top = top
        flange = self.fingertip_length  # flange height = fingertip height + this
        grasp_z = z_top - self.grasp_depth + flange
        hover_z = z_top + self.hover + flange
        dx, dy, dz = self.drop_point
        steps = [
            ("open gripper", lambda: self.set_gripper(False)),
            ("move above block", lambda: self.move_to(x, y, hover_z)),
            ("descend", lambda: self.move_line(x, y, grasp_z)),
            ("close gripper", lambda: self.set_gripper(True)),
            ("lift", lambda: self.move_line(x, y, hover_z)),
            ("move above bin", lambda: self.move_to(dx, dy, dz + flange)),
            ("release", lambda: self.set_gripper(False)),
            ("retreat from bin", lambda: self.move_line(dx, dy, dz + flange + self.hover)),
        ]
        for name, step in steps:
            self.get_logger().info(f"-> {name}")
            if not step():
                self.get_logger().error(f"Failed to {name}")
                return False
        return True

    def run(self):
        """Main loop: tuck, wait for a block, pick it, drop it, repeat."""
        while self.joint_state is None and rclpy.ok():
            time.sleep(0.1)
        for client in (self.ik_client, self.plan_client, self.line_client, self.gripper_client):
            client.wait_for_service()
        self.get_logger().info("Ready")
        while rclpy.ok():
            if not self.go_tuck():
                self.get_logger().error("Could not reach the tuck pose; retrying")
                time.sleep(1.0)
                continue
            top = self.wait_for_block()
            if top is None:
                break
            self.get_logger().info(f"Block at ({top[0]:.3f}, {top[1]:.3f}, {top[2]:.3f})")
            if self.pick_and_drop(top):
                self.get_logger().info("Block dropped in the bin")

def main():
    rclpy.init()
    node = PickNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()