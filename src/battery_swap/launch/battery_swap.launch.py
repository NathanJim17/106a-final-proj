"""Launch file for the battery_swap package."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for battery_swap."""
    # Aruco Launch
    aruco_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros2_aruco'),
                'launch',
                'aruco_recognition.launch.py'
            )
        ),
    )

    # Battery swap node
    battery_swap_node = Node(
        package='battery_swap',
        executable='main',
        name='battery_swap',
        output='screen',
    )

    return LaunchDescription([
        aruco_launch,
        battery_swap_node,
    ])
