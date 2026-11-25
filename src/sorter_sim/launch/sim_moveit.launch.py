"""Starts the MuJoCo simulation, robot_state_publisher and MoveIt for a simulated UR7e."""
import os 

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    launch_rviz = LaunchConfiguration("launch_rviz")

    # UR7e's URDF 
    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ",
            PathJoinSubstitution([FindPackageShare("ur_description"), "urdf", "ur.urdf.xacro"]),
            " ur_type:=ur7e name:=ur", 
        ]),
        value_type=str,
    )

    # Reads URDF + /joint_states and publishes TF for every link of the arm
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        output="screen",
    )

    # Your MuJoCo simulation: publishes /joint_states and runs the trajectory action
    mujoco_bridge_node = Node(
        package="sorter_sim",
        executable="mujoco_bridge",
        output="screen",
    )

    # MoveIt's own UR launch: move_group (the planner) + RViz with the MotionPlanning panel
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ur_moveit_config"), "launch", "ur_moveit.launch.py")),
        launch_arguments={
            "ur_type": "ur7e",
            "launch_rviz": launch_rviz,
            "launch_servo": "false",
        }.items(),
    )

    # Adds the floor, belt and gripper boxes to MoveIt's planning scene
    obstacles_node = Node(
        package="planning",
        executable="planning_scene_obstacles",
        parameters=[{"obstacles_config": os.path.join(
            get_package_share_directory("sorter_sim"), "config", "sim_obstacles.yaml")}],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("launch_rviz", default_value="true",
                              description="Open RViz with the MoveIt MotionPlanning panel"),
        mujoco_bridge_node,
        robot_state_publisher_node,
        moveit,
        obstacles_node,
    ])