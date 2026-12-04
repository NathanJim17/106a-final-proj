import copy
import rclpy
import rclpy.time
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation as R

from battery_swap.ik import IKPlanner

TURTLEBOT_Z_BUFFER = 0.1

class BatterySwapNode(Node):
    def __init__(self):
        super().__init__('battery_swap')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tag_id = 5
        self.joint_state = None
        self.start_joints = None
        self.is_moving = False

        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1
        )

        self.exec_ac = ActionClient(
            self, FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.switch_cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.ik_planner = IKPlanner()
        self._switch_to_trajectory_controller()
        self.create_timer(0.05, self.step)

    def step(self):
        if self.is_moving:
            self.get_logger().info('Arm is moving, waiting...', throttle_duration_sec=1.0)
            return

        if self.joint_state is None:
            self.get_logger().info('Waiting for joint states...', throttle_duration_sec=2.0)
            return

        tag_transform = self.tag_transform(self.tag_id)
        if tag_transform is None:
            return

        pos = tag_transform.transform.translation
        self.get_logger().info(
            f'AR tag {self.tag_id} found at ({pos.x:.3f}, {pos.y:.3f}, {pos.z:.3f})'
        )
        target_z = pos.z + TURTLEBOT_Z_BUFFER
        self.get_logger().info(f'Moving arm to ({pos.x:.3f}, {pos.y:.3f}, {target_z:.3f})')
        self.move_arm(pos.x, pos.y, target_z)


    def joint_state_callback(self, msg: JointState):
        self.joint_state = msg
        if self.start_joints is None:
            self.start_joints = copy.deepcopy(msg)
            self.get_logger().info('Recorded the start pose, we will come back here to look for the tape')

    def tag_transform(self, marker_id):
        target_frame = 'base_link'
        source_frame = f'ar_marker_{marker_id}'

        try:
            transform = self.tf_buffer.lookup_transform(target_frame, source_frame, rclpy.time.Time())

            transform_time = rclpy.time.Time.from_msg(
                transform.header.stamp
            )

            now = self.get_clock().now()
            age = (now - transform_time).nanoseconds / 1e9

            if age > 1.0:  # 200 ms
                self.get_logger().info("Transform is stale")
                return None

            return transform

        except Exception as e:
            self.get_logger().info(f"Waiting for AR tag {marker_id}")
            return None

    def move_arm(self, x, y, z):
        if self.joint_state is None:
            return

        computed_states = self.ik_planner.compute_ik(self.joint_state, x, y, z)
        if computed_states is None:
            self.get_logger().error("Failed to compute IK")
            return

        traj = self.ik_planner.plan_to_joints(computed_states)
        if traj is None:
            self.get_logger().error("Failed to plan to position")
            return

        self.get_logger().info("Planned to position")
        self.is_moving = True
        self._execute_joint_trajectory(traj.joint_trajectory)

    def _execute_joint_trajectory(self, joint_traj):
        self.get_logger().info('Waiting for controller action server...')
        if not self.exec_ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Controller action server not available')
            self.is_moving = False
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        self.get_logger().info('Sending trajectory to controller...')
        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'Goal send failed: {e}')
            self.is_moving = False
            return

        if not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            self.is_moving = False
            return

        self.get_logger().info('Executing...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_traj_done)

    def _on_traj_done(self, future):
        try:
            result = future.result().result
            if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                self.get_logger().error(
                    f'Execution failed with error code {result.error_code}: {result.error_string}'
                )
            else:
                self.get_logger().info('Execution complete.')
        except Exception as e:
            self.get_logger().error(f'Execution failed: {e}')
        finally:
            self.is_moving = False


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
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
