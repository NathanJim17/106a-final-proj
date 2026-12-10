"""The whole battery swap on the real robots, from one terminal (start the UR driver and the gripper the lab
way first, and bring up the TurtleBot).

  ros2 launch battery_swap battery_swap.launch.py                       # two-slot: the TurtleBot stops
  ros2 launch battery_swap battery_swap.launch.py mode:=moving          # swap while it drives past
  ros2 launch battery_swap battery_swap.launch.py gripper_starts_closed:=true
  ros2 launch battery_swap battery_swap.launch.py turtlebot:=false      # arm side only
  ros2 launch battery_swap battery_swap.launch.py mode:=rack_test       # no TurtleBot: pick from the rack, put back
  ros2 launch battery_swap battery_swap.launch.py log_level:=info       # every node's info logs, not just warnings/errors
  ros2 launch battery_swap battery_swap.launch.py gui:=false            # no dashboard window
  ros2 launch battery_swap battery_swap.launch.py gui_wrist_topic:=/camera/camera/color/image_raw/compressed
                                                  # smooth wrist view (needs ros-humble-compressed-image-transport)

Starts the RealSense, the camera TF, MoveIt, the lab obstacles, the ArUco tag finder, the station and
(turtlebot:=true) the TurtleBot's virtual_battery + amr_driver, and (gui:=true) the dashboard. Both modes find the TurtleBot's slots from
its ArUco tag. Then trigger a swap:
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

# Moving mode (12/9): the TurtleBot doesn't stop; the arm follows its ArUco tag (visual servoing, with
# pass_speed as the feedforward). station_x: the driver starts the pass (ARRIVING) on a forward leg at least
# `approach` (0.5 m) before it. tray_slots: the slots with the robot at station_x, only used for where the arm
# waits (with tag_to_slots) and for the pack tops (z). Slots: tag 2 measured at (0.08, 0.707) with the robot at
# 0.95, plus tag_to_slots, 10 cm back for 0.85.
MOVING_STATION_X = 0.85
MOVING_TRAY_SLOTS = [0.025, 0.842, 0.02, -0.04, 0.842, 0.02]
# The TurtleBot's speed through the station: the driver drives it, the arm uses it as the feedforward. 3 cm/s:
# lining up, lowering, letting go, over, lowering, grabbing and lifting take ~9 s, so the tray moves ~27 cm, inside
# the arm's reach window (track_x_min..track_x_max, 37 cm). 12/10: 4.5 cm/s (3 worked, 6 too fast; 5 and 4.5 tried, now 4)
MOVING_PASS_SPEED = 0.04
# Where the arm starts following a slot (base_link x); below it the slot is out of reach
MOVING_TRACK_X_MIN = -0.20
# 12/10: the TurtleBot keeps its cruise speed through the run-up and slows to pass_speed once the arm sees the tag
# (SWAPPING), or at the latest 2 cm before the first
# slot gets to track_x_min. A slot is at (its tray_slots x) + (odom x - station_x), so that's at odom x 0.605
MOVING_SLOW_DOWN_X = MOVING_STATION_X + MOVING_TRACK_X_MIN - max(MOVING_TRAY_SLOTS[0::3]) - 0.02
MOVING_PARAMS = {
    # Waiting for it, like stop mode: wrist at -180 (camera toward the arm), gripper at y 0.80 (camera at 0.67,
    # near the tag's line), 20 cm up the lane from the tag (35 would be out of reach that far out)
    'watch_yaw': -180.0, 'watch_y': 0.80, 'look_ahead': 0.20,
    'pass_speed': MOVING_PASS_SPEED,
    'track_x_min': MOVING_TRACK_X_MIN,
    # 12/10: follow the slot to x 0.28 (default 0.22): IK along the lab lane, tool down, 4 cm over the pack tops,
    # still has the elbow bent (-0.48 rad, J condition 25) there; fully stretched around 0.35
    'track_x_max': 0.28,
    # Servo through forward_velocity_controller, like lab 7's PID mode: the trajectory controller accepted the
    # servo's short trajectories but never moved the arm (12/10)
    'servo_command': 'velocity',
}

# What the TurtleBot does at the station in each mode
DRIVER = {
    'two_slot': {'stop_at_station': True},  # stops at the arm
    'moving': {'pass_speed': MOVING_PASS_SPEED,  # drives through slowly while the arm follows the tag
               'slow_down_x': MOVING_SLOW_DOWN_X},
    'rack_test': None,  # no TurtleBot: the arm picks the charged pack from the rack and puts it back
}


# The dashboard window: closing it shouldn't stop the robots, so the shutdown handler skips it
GUI_ACTIONS = []


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in DRIVER:
        raise RuntimeError(f'mode:={mode!r}: use one of {", ".join(DRIVER)}')
    gripper_closed = LaunchConfiguration('gripper_starts_closed').perform(context).lower() == 'true'
    station_x = MOVING_STATION_X if mode == 'moving' else LAB_STATION_X
    tray_slots = MOVING_TRAY_SLOTS if mode == 'moving' else LAB_TRAY_SLOTS
    turtlebot = LaunchConfiguration('turtlebot').perform(context).lower() == 'true'
    # Lab stack (camera, TF, obstacles, ArUco) at log_level; the station and the TurtleBot nodes at swap_log_level
    log_level = LaunchConfiguration('log_level').perform(context)
    swap_log_level = LaunchConfiguration('swap_log_level').perform(context)
    quiet = ['--ros-args', '--log-level', log_level]
    swap_quiet = ['--ros-args', '--log-level', swap_log_level]

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1920x1080x30',
            'log_level': log_level,
        }.items(),
    )

    # Camera TF: wrist_3_link -> camera_link, the root of the RealSense's own frames, so the point cloud
    # (camera_depth_optical_frame) and the ArUco tags (camera_color_optical_frame) both connect to base_link
    tf_node = Node(package='battery_swap', executable='tf', name='camera_tf', output='screen',
                   arguments=quiet)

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
        arguments=quiet,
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
        ],
        arguments=quiet,  # at info it logs every detection
    )

    battery_swap_node = Node(
        package='battery_swap',
        executable='main',
        name='battery_swap',
        output='screen',
        arguments=swap_quiet,
        parameters=[{'swap_mode': mode, 'gripper_starts_closed': gripper_closed, 'rack_bays': LAB_RACK_BAYS,
                     # Over the TurtleBot the wrist is at the default -180 (camera toward the arm): at 0 the
                     # camera mount ran into the computer box and IK failed (12/9)
                     # 12/10: 0.25 of the joints' full speed for MoveIt's moves (straight lines too). 1.0 was fine
                     # with the pendant's speed slider at ~20%; at 100% (for the servoing) it was too fast to pick
                     # up a pack. The visual servoing has its own limits (servo_max_speed, servo_max_joint_speed)
                     'velocity_scaling': 0.25,
                     'station_x': station_x,
                     'tray_slots': tray_slots,
                     'tag_to_slots': [0.045, 0.135, -0.025, 0.135]},
                    MOVING_PARAMS if mode == 'moving' else {}],
    )

    actions = [realsense_launch, tf_node, moveit_launch, planning_scene_obstacles_node, aruco_node,
               battery_swap_node]

    if turtlebot and DRIVER[mode] is not None:
        # The TurtleBot side, run from this computer (it drives the TurtleBot over the network)
        actions.append(Node(package='amr', executable='virtual_battery', output='screen',
                            arguments=swap_quiet))
        actions.append(Node(package='amr', executable='amr_driver', output='screen',
                            arguments=swap_quiet, parameters=[DRIVER[mode], {'station_x': station_x}]))

    if LaunchConfiguration('gui').perform(context).lower() == 'true':
        gui_node = Node(
            package='battery_swap',
            executable='gui',
            name='swap_gui',
            output='screen',
            arguments=swap_quiet,
            parameters=[{
                'wrist_topic': LaunchConfiguration('gui_wrist_topic').perform(context),
                'tb_topic': LaunchConfiguration('gui_tb_topic').perform(context),
            }],
        )
        GUI_ACTIONS.append(gui_node)
        actions.append(gui_node)

    return actions


def shutdown_unless_gui(event, context):
    """Any process exiting stops everything, except the dashboard (its window was just closed)."""
    if event.action in GUI_ACTIONS:
        return None
    return [EmitEvent(event=Shutdown(reason='A launched process exited'))]


def generate_launch_description():
    # -------------------------
    # Global shutdown on any process exit
    # -------------------------
    shutdown_on_any_exit = RegisterEventHandler(OnProcessExit(on_exit=shutdown_unless_gui))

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
        DeclareLaunchArgument('log_level', default_value='warn',
                              description='Log level of the lab stack (camera, TF, obstacles, ArUco): '
                                          'debug, info, warn, error or fatal. MoveIt keeps its own'),
        DeclareLaunchArgument('swap_log_level', default_value='info',
                              description="Log level of the station and the TurtleBot's nodes (their info lines "
                                          'are the swap progress: READY, SWAPPING, ...)'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the dashboard window'),
        DeclareLaunchArgument('gui_wrist_topic', default_value='/camera/camera/color/image_raw',
                              description='Wrist camera for the dashboard. Raw shows ~5 fps; '
                                          '/camera/camera/color/image_raw/compressed shows ~30 but needs '
                                          'ros-humble-compressed-image-transport'),
        DeclareLaunchArgument('gui_tb_topic', default_value='/apple/image_raw',
                              description="TurtleBot camera for the dashboard. It runs on the TurtleBot once "
                                          "it's brought up and publishes under its name, like in the labs"),
        OpaqueFunction(function=nodes),

        # Global handler (keep at end)
        shutdown_on_any_exit,
    ])
