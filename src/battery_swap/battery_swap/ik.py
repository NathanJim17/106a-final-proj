import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK, GetMotionPlan, GetCartesianPath
from moveit_msgs.msg import PositionIKRequest, Constraints, JointConstraint
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
import sys


# Example usage:
# -------------------------------------------------
# current joint state (replace with your robot's)
# current_state = JointState()
# current_state.name = [
#     'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
#     'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
# ]
# current_state.position = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]

# Compute IK for target point
# ik_solution = node.compute_ik(current_state, 0.4, 0.1, 0.3)

# if ik_solution:
#     # Plan motion to the found joint configuration
#     trajectory = node.plan_to_joints(ik_solution)
#     if trajectory:
#         node.get_logger().info('Trajectory ready to execute.')


class IKPlanner(Node):
    def __init__(self):
        super().__init__('ik_planner')

        # ---- Clients ----
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.line_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')

        for srv, name in [(self.ik_client, 'compute_ik'),
                          (self.plan_client, 'plan_kinematic_path'),
                          (self.line_client, 'compute_cartesian_path')]:
            while not srv.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Waiting for /{name} service...')

    # -----------------------------------------------------------
    # TODO: Compute IK for a given (x, y, z) + quat and current robot joint state
    # -----------------------------------------------------------
    def compute_ik(self, current_joint_state, x, y, z,
                   qx=0.0, qy=1.0, qz=0.0, qw=0.0): # Think about why the default quaternion is like this. Why is qy=1?
        pose = PoseStamped()
        # MoveIt's own frame (= base_link for the UR, no offset): no TF lookup, so a TurtleBot's base_link
        # on the same domain can't break IK (it did: code -21, frame transform failure)
        pose.header.frame_id = 'world'
         # TODO: There are multiple parts/lines to fill here!
        pose.pose.position = Point(x=x, y=y, z=z)
        pose.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)

        ik_req = GetPositionIK.Request()
        # TODO: Lookup the format for ik request and build ik_req by filling in necessary parameters. What is your end-effector link name?
        ik_req.ik_request.avoid_collisions = True
        ik_req.ik_request.timeout = Duration(sec=5)
        ik_req.ik_request.group_name = 'ur_manipulator'

        ik_req.ik_request.pose_stamped = pose
        ik_req.ik_request.ik_link_name = "wrist_3_link"
        ik_req.ik_request.robot_state.joint_state = current_joint_state


        future = self.ik_client.call_async(ik_req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error('IK service failed.')
            return None

        result = future.result()
        if result.error_code.val != result.error_code.SUCCESS:
            self.get_logger().error(f'IK failed, code: {result.error_code.val}')
            return None

        self.get_logger().info('IK solution found.')
        return result.solution.joint_state

    # -----------------------------------------------------------
    # Plan motion given a desired joint configuration
    # -----------------------------------------------------------
    def plan_to_joints(self, target_joint_state, velocity_scaling=1.0):
        req = GetMotionPlan.Request()
        req.motion_plan_request.group_name = 'ur_manipulator'
        req.motion_plan_request.allowed_planning_time = 5.0
        req.motion_plan_request.planner_id = "RRTConnectkConfigDefault"
        req.motion_plan_request.start_state.is_diff = True  # start from where the arm is now
        # Slow the trajectory down (1.0 = the joints' max speed)
        req.motion_plan_request.max_velocity_scaling_factor = velocity_scaling
        req.motion_plan_request.max_acceleration_scaling_factor = velocity_scaling

        goal_constraints = Constraints()
        for name, pos in zip(target_joint_state.name, target_joint_state.position):
            goal_constraints.joint_constraints.append(
                JointConstraint(
                    joint_name=name,
                    position=pos,
                    tolerance_above=0.01,
                    tolerance_below=0.01,
                    weight=1.0
                )
            )

        req.motion_plan_request.goal_constraints.append(goal_constraints)
        future = self.plan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error('Planning service failed.')
            return None

        result = future.result()
        if result.motion_plan_response.error_code.val != 1:
            self.get_logger().error('Planning failed.')
            return None

        self.get_logger().info('Motion plan computed successfully.')
        return result.motion_plan_response.trajectory


    # -----------------------------------------------------------
    # Straight-line move of wrist_3_link to (x, y, z), tool pointing down
    # -----------------------------------------------------------
    def plan_line(self, current_joint_state, x, y, z,
                  qx=0.0, qy=1.0, qz=0.0, qw=0.0):
        """A JointTrajectory that moves the flange in a straight line, or None.

        For the short moves straight down to a pack and back up: a regular plan could swing
        the gripper around on the way and knock the pack over.
        """
        req = GetCartesianPath.Request()
        req.header.frame_id = 'world'  # see compute_ik
        req.start_state.joint_state = current_joint_state
        req.start_state.is_diff = True
        req.group_name = 'ur_manipulator'
        req.link_name = 'wrist_3_link'
        req.waypoints = [Pose(position=Point(x=float(x), y=float(y), z=float(z)),
                              orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))]
        req.max_step = 0.01  # check the path every 1 cm
        req.avoid_collisions = True

        future = self.line_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()
        if result is None or result.fraction < 0.99:  # fraction = how much of the line it could do
            self.get_logger().error('Straight-line plan failed' +
                                    ('' if result is None else f' ({result.fraction:.0%} of the way, {result.error_code=})'))
            return None
        return result.solution.joint_trajectory


def main(args=None):
    rclpy.init(args=args)
    node = IKPlanner()

    # ---------- Test setup ----------
    current_state = JointState()
    current_state.name = [
        'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
        'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
    ]

    current_state.position = [4.722, -1.850, -1.425, -1.405, 1.593, -3.141]

    # ---------- Run IK ----------
    node.get_logger().info("Testing IK computation...")
    ik_result = node.compute_ik(current_state, 0.125, 0.611, 0.423)

    # ---------- Check correctness ----------
    if ik_result is None:
        node.get_logger().error("IK computation returned None.")
        sys.exit(1)

    if not hasattr(ik_result, "name") or not hasattr(ik_result, "position"):
        node.get_logger().error("IK result missing required fields (name, position).")
        sys.exit(1)

    if len(ik_result.name) != len(ik_result.position):
        node.get_logger().error("IK joint names and positions length mismatch.")
        sys.exit(1)

    if len(ik_result.name) < 6:
        node.get_logger().error("IK returned fewer than 6 joints — likely incorrect.")
        sys.exit(1)

    node.get_logger().info("IK check passed.")

    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

