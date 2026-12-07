"""Launch file for the battery_swap package."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for battery_swap."""
    ur_type = LaunchConfiguration('ur_type', default='ur7e')
    launch_rviz = LaunchConfiguration('launch_rviz', default='true')

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('realsense2_camera'),
                'launch',
                'rs_launch.py',
            )
        ),
        launch_arguments={
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1920x1080x30',
        }.items(),
    )

    # Static TF node (wrist_3_link -> camera_depth_optical_frame)
    tf_node = Node(
        package='battery_swap',
        executable='tf',
        name='tf_node',
        output='screen',
    )

    # MoveIt include
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ur_moveit_config'),
                'launch',
                'ur_moveit.launch.py',
            )
        ),
        launch_arguments={
            'ur_type': ur_type,
            'launch_rviz': launch_rviz,
        }.items(),
    )

    # Add workstation and tool collision geometry to the MoveIt planning scene
    planning_scene_obstacles_node = Node(
        package='planning',
        executable='planning_scene_obstacles',
        name='planning_scene_obstacles',
        output='screen',
        parameters=[{
            'obstacles_config': os.path.join(
                get_package_share_directory('planning'),
                'config',
                'obstacles.yaml',
            )
        }],
    )

    # ArUco tag finder, with ros2_aruco's settings except the size: the tag on the TurtleBot is 55 mm
    # (that config says 0.15 m, and a wrong size scales every distance it reports)
    aruco_node = Node(
        package='ros2_aruco',
        executable='aruco_node',
        parameters=[
            os.path.join(get_package_share_directory('ros2_aruco'), 'config', 'aruco_parameters.yaml'),
            {'marker_size': 0.055},
        ],
    )

    # Battery swap node
    battery_swap_node = Node(
        package='battery_swap',
        executable='main',
        name='battery_swap',
        output='screen',
    )

    # -------------------------
    # Global shutdown on any process exit
    # -------------------------
    shutdown_on_any_exit = RegisterEventHandler(
        OnProcessExit(
            on_exit=[
                EmitEvent(event=Shutdown(reason='A launched process exited'))
            ]
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'ur_type',
            default_value='ur7e',
            description='Type/series of used UR robot',
        ),
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='true',
            description='Launch RViz with MoveIt',
        ),

        # Actions
        realsense_launch,
        tf_node,
        moveit_launch,
        planning_scene_obstacles_node,
        aruco_node,
        battery_swap_node,

        # Global handler (keep at end)
        shutdown_on_any_exit,
    ])
