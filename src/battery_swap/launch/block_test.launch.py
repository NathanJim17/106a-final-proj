"""TEMPORARY: everything pick_place_test needs on the real arm, except the arm driver and the test itself.

RealSense + the lab's camera TF + block_detector + MoveIt + obstacles. Same as planning's
lab5_bringup, but with block_detector instead of process_pointcloud (which puts the blue tape on
/cube_pose). Then, in another terminal: ros2 run battery_swap pick_place_test

  ros2 launch battery_swap block_test.launch.py
  ros2 launch battery_swap block_test.launch.py camera_frame:=camera_optical_frame  (see block_detector)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={'pointcloud.enable': 'true',
                          'rgb_camera.color_profile': '1920x1080x30'}.items(),
    )
    # Lab 5's camera TF: wrist_3_link -> camera_depth_optical_frame (the frame the cloud comes in)
    camera_tf = Node(package='planning', executable='tf', name='camera_tf', output='screen')
    block_detector = Node(
        package='perception', executable='block_detector', name='block_detector', output='screen',
        parameters=[{'camera_frame': LaunchConfiguration('camera_frame')}],
    )
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')),
        launch_arguments={'ur_type': LaunchConfiguration('ur_type'),
                          'launch_rviz': LaunchConfiguration('launch_rviz')}.items(),
    )
    obstacles = Node(
        package='planning', executable='planning_scene_obstacles', name='planning_scene_obstacles',
        output='screen',
        parameters=[{'obstacles_config': os.path.join(
            get_package_share_directory('planning'), 'config', 'obstacles.yaml')}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur7e'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('camera_frame', default_value='',
                              description="Camera TF frame, if it isn't the cloud's frame_id"),
        realsense, camera_tf, block_detector, moveit, obstacles,
    ])
