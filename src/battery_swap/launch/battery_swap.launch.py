"""The whole battery swap on the real robots, from one terminal (start the UR driver and the gripper the lab
way first, and bring up the TurtleBot).

  ros2 launch battery_swap battery_swap.launch.py                       # two-slot: the TurtleBot stops
  ros2 launch battery_swap battery_swap.launch.py mode:=moving          # swap while it drives past
  ros2 launch battery_swap battery_swap.launch.py gripper_starts_closed:=true
  ros2 launch battery_swap battery_swap.launch.py turtlebot:=false      # arm side only
  ros2 launch battery_swap battery_swap.launch.py mode:=rack_test       # no TurtleBot: pick from the rack, put back

Starts the RealSense, the camera TF, MoveIt, the lab obstacles, the ArUco tag finder, the station and
(turtlebot:=true) the TurtleBot's virtual_battery + amr_driver. In moving mode also a block_detector
looking at the TurtleBot's plate for the dead pack (/tray_cube_pose). Then trigger a swap:
  ros2 service call /drain_battery std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The rack in the lab: pack-top centers in base_link [x1, y1, z1, x2, y2, z2] (12/7: the sim's spot, y 0.335 /
# 0.405, is off the lab table's edge, so 10 cm farther onto the table; and the arm grabbed 3 cm above the packs,
# so pack tops at -0.183)
# 12/9: the arm went to the pocket nearer the computer for bay 0, so the pockets are one pocket (7 cm) nearer
# the arm than 0.525 / 0.595: bay 0 (charged pack, nearer the arm) at 0.455, bay 1 at 0.525
LAB_RACK_BAYS = [-0.35, 0.455, -0.17, -0.35, 0.525, -0.17]

# The TurtleBot's slots when it stops: [x1, y1, z1, x2, y2, z2] in base_link. x and y only set where the arm
# waits holding the charged pack (the real x, y come from the tag). 12/9: y 0.80, so with the wrist at -180 the
# camera (13 cm toward the arm from the gripper) is at y 0.67, the spot where it saw the tag well with the wrist
# at 0 and the gripper at 0.54. z = pack tops.
LAB_TRAY_SLOTS = [0.028, 0.80, 0.02, -0.042, 0.80, 0.02]

# Where the TurtleBot stops at the arm, in its odom x (m from where its bringup started). 12/8: 30 cm past
# the 0.65 it stopped at, so it's under where the arm waits. The driver and the station both get it.
LAB_STATION_X = 0.95

# Moving mode (12/9): the TurtleBot doesn't stop and the tag isn't used, so tray_slots are the REAL slots (with
# the robot at station_x), and the camera (tray_detector) corrects them. station_x is where the tray is halfway
# through the ~7 s ride-along, which covers about +-18 cm: 0.78 keeps the slots near base_link x 0 there and the
# robot short of the lane end (1.1). Slots: tag 2 measured at (0.08, 0.707) with the robot at 0.95, plus the
# stop-mode offsets, moved 17 cm back for 0.78, and y 1.2 cm nearer the arm so the gripper clears the computer
# box (stop mode reaches the real slots, so they are no farther). Estimates: the camera corrects them every pass.
MOVING_STATION_X = 0.78
MOVING_TRAY_SLOTS = [0.045, 0.82, 0.03, -0.035, 0.83, 0.03]

# What the TurtleBot does at the station in each mode
DRIVER = {
    'two_slot': {'stop_at_station': True},  # stops at the arm
    'moving': {'pass_speed': 0.05},  # drives through slowly while the arm rides along
    'rack_test': None,  # no TurtleBot: the arm picks the charged pack from the rack and puts it back
}


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in DRIVER:
        raise RuntimeError(f'mode:={mode!r}: use one of {", ".join(DRIVER)}')
    gripper_closed = LaunchConfiguration('gripper_starts_closed').perform(context).lower() == 'true'
    station_x = MOVING_STATION_X if mode == 'moving' else LAB_STATION_X
    tray_slots = MOVING_TRAY_SLOTS if mode == 'moving' else LAB_TRAY_SLOTS
    turtlebot = LaunchConfiguration('turtlebot').perform(context).lower() == 'true'

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1920x1080x30',
        }.items(),
    )

    # Camera TF: wrist_3_link -> camera_link, the root of the RealSense's own frames, so the point cloud
    # (camera_depth_optical_frame) and the ArUco tags (camera_color_optical_frame) both connect to base_link
    tf_node = Node(package='battery_swap', executable='tf', name='camera_tf', output='screen')

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')),
        launch_arguments={
            'ur_type': LaunchConfiguration('ur_type'),
            'launch_rviz': LaunchConfiguration('launch_rviz'),
        }.items(),
    )

    # Add workstation and tool collision geometry to the MoveIt planning scene
    planning_scene_obstacles_node = Node(
        package='planning',
        executable='planning_scene_obstacles',
        name='planning_scene_obstacles',
        output='screen',
        parameters=[{
            'obstacles_config': os.path.join(get_package_share_directory('planning'), 'config', 'obstacles.yaml')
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
        ]

    )

    battery_swap_node = Node(
        package='battery_swap',
        executable='main',
        name='battery_swap',
        output='screen',
        parameters=[{'swap_mode': mode, 'gripper_starts_closed': gripper_closed, 'rack_bays': LAB_RACK_BAYS,
                     # Over the TurtleBot the wrist is at the default -180 (camera toward the arm): at 0 the
                     # camera mount ran into the computer box and IK failed (12/9)
                     'velocity_scaling': 1.0,  # 12/9: the joints' full speed (default 0.3)
                     'station_x': LAB_STATION_X,
                     'tray_slots': LAB_TRAY_SLOTS,
                     'tag_to_slots': [0.045, 0.135, -0.02, 0.135]}],
    )

    actions = [realsense_launch, tf_node, moveit_launch, planning_scene_obstacles_node, aruco_node,
               battery_swap_node]

    if mode == 'moving':
        # The dead pack on the TurtleBot's plate, for the camera correction: block_detector with the plate as
        # its "table" (lab: pack tops at z 0.03, so the plate is at about -0.002) and the lane as its search area,
        # on /tray_cube_pose. Estimates: check /tray_cube_pose against the real pack in lab.
        actions.append(Node(
            package='perception',
            executable='block_detector',
            name='tray_detector',
            output='screen',
            parameters=[{
                'camera_frame': LaunchConfiguration('camera_frame'),
                'table_z': -0.002,  # plate top: pack tops (0.03) minus a pack (0.032)
                'y_range': [0.60, 0.95],  # the packs lie across the robot, about y 0.79 to 0.89
                'max_height': 0.05,
                'max_size': 0.12,  # a pack is 101.6 mm long
            }],
            remappings=[('/cube_pose', '/tray_cube_pose')],
        ))

    if turtlebot and DRIVER[mode] is not None:
        # The TurtleBot side, run from this computer (it drives the TurtleBot over the network)
        actions.append(Node(package='amr', executable='virtual_battery', output='screen'))
        actions.append(Node(package='amr', executable='amr_driver', output='screen', parameters=[DRIVER[mode], {'station_x': station_x}]))

    return actions


def generate_launch_description():
    # -------------------------
    # Global shutdown on any process exit
    # -------------------------
    shutdown_on_any_exit = RegisterEventHandler(
        OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason='A launched process exited'))])
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='two_slot',
                              description='two_slot (the TurtleBot stops), moving (swap while it drives past) '
                                          'or rack_test (no TurtleBot: pick from the rack and put it back)'),
        DeclareLaunchArgument('ur_type', default_value='ur7e', description='Type/series of used UR robot'),
        DeclareLaunchArgument('launch_rviz', default_value='true', description='Launch RViz with MoveIt'),
        DeclareLaunchArgument('gripper_starts_closed', default_value='false',
                              description='true if the gripper is closed now: the station opens it first'),
        DeclareLaunchArgument('turtlebot', default_value='true',
                              description="Also run the TurtleBot's virtual_battery and amr_driver from here"),
        DeclareLaunchArgument('camera_frame', default_value='',
                              description="moving mode: camera TF frame for block_detector, if it isn't the "
                                          "cloud's frame_id"),
        OpaqueFunction(function=nodes),

        # Global handler (keep at end)
        shutdown_on_any_exit,
    ])
