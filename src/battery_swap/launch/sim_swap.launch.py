"""The whole battery swap in sim, in one terminal: MuJoCo + MoveIt, the TurtleBot side and the arm station.

  ros2 launch battery_swap sim_swap.launch.py                     # moving swap, with RViz
  ros2 launch battery_swap sim_swap.launch.py mode:=two_slot      # the TurtleBot stops at the arm
  ros2 launch battery_swap sim_swap.launch.py launch_rviz:=false

Then, in another terminal, trigger a swap (the battery also drains on its own as the robot drives):
  ros2 service call /drain_battery std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# What the TurtleBot does at the station in each mode
DRIVER = {
    'moving': {'pass_speed': 0.05},  # drives through slowly while the arm rides along
    'two_slot': {'stop_at_station': True},  # stops at the arm
}


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in DRIVER:
        raise RuntimeError(f'mode:={mode!r}: use one of {", ".join(DRIVER)}')

    # MuJoCo (with its viewer), robot_state_publisher, MoveIt and the obstacles
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sorter_sim'), 'launch', 'sim_moveit.launch.py')),
        launch_arguments={'launch_rviz': LaunchConfiguration('launch_rviz')}.items(),
    )
    battery = Node(package='amr', executable='virtual_battery', output='screen')
    driver = Node(package='amr', executable='amr_driver', output='screen', parameters=[DRIVER[mode]])
    # The station plans with MoveIt as soon as it starts: give move_group time to come up first
    station = TimerAction(period=10.0, actions=[
        Node(package='battery_swap', executable='main', output='screen', parameters=[{'swap_mode': mode}]),
    ])
    return [sim, battery, driver, station]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='moving',
                              description='moving (swap while it drives past) or two_slot (it stops)'),
        DeclareLaunchArgument('launch_rviz', default_value='true',
                              description='Open RViz with the MoveIt MotionPlanning panel'),
        OpaqueFunction(function=nodes),
    ])
