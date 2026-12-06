"""Full guarded three-cube mission: Gazebo + saved-map Nav2 + supervisor + guard + mission node.

    ros2 launch competition_bringup competition_task_claude_full_mission.launch.py gui:=true

Architecture (unchanged, reused through the existing launch files):
  competition.launch.py       Gazebo, bridges, cmd_vel_guard (/cmd_vel -> drive)
  competition_nav2.launch.py  saved map, AMCL, Nav2, camera detector and
                              nav2_safety_supervisor with controlled contact.
                              The supervisor's Nav2 input is remapped to
                              /competition/task_command; the mission node relays
                              /nav2_cmd_vel there and sends contact requests.
The mission node never publishes /cmd_vel. Full competition mode:
short_push_test:=false, order:=green,red,blue (defaults).
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MAP_REL = 'maps/competition_mapping/20261125T103259Z_572d1928/map.yaml'
# Any other process whose command line contains one of these is a second mission node.
CONFLICT_MARKERS = (b'cube_pusher',)


def default_map():
    # Works for both symlink and copy installs: try the source tree, then
    # the workspace that contains install/competition_bringup.
    roots = [Path(__file__).resolve().parents[3],
             Path(get_package_prefix('competition_bringup')).resolve().parents[1]]
    for root in roots:
        if (root / MAP_REL).is_file():
            return str(root / MAP_REL)
    return str(roots[-1] / MAP_REL)


def preflight(context):
    """Refuse to start while another mission node (old or new) is running."""
    me = os.getpid()
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == me:
            continue
        try:
            command = (proc / 'cmdline').read_bytes().replace(b'\0', b' ')
        except (OSError, PermissionError):
            continue
        if any(marker in command for marker in CONFLICT_MARKERS):
            raise RuntimeError('Another cube_pusher/mission process is running (pid %s): %s'
                               % (proc.name, command[:120].decode(errors='replace')))
    if LaunchConfiguration('short_push_test').perform(context).lower() not in ('false', '0'):
        print('[WARN] short_push_test is not false: this run cannot be a competition run')
    return []


def generate_launch_description():
    bringup = Path(get_package_share_directory('competition_bringup'))
    # Guarded navigation: supervisor stays enabled, controlled contact on, and the
    # supervisor reads Nav2 commands from the mission node's relay topic.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'launch/competition_nav2.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'map': LaunchConfiguration('map'),
            'enable_motion': LaunchConfiguration('enable_motion'),
            'enable_controlled_contact': LaunchConfiguration('enable_motion'),
            'supervisor_command_topic': '/competition/task_command',
        }.items())
    mission = Node(package='competition_bringup',
                   executable='cube_pusher_claude_full_mission.py',
                   condition=IfCondition(LaunchConfiguration('enable_motion')),
                   parameters=[{'use_sim_time': True,
                                'order': LaunchConfiguration('order'),
                                'short_push_test': ParameterValue(
                                    LaunchConfiguration('short_push_test'), value_type=bool),
                                'abort_at_deadline': ParameterValue(
                                    LaunchConfiguration('abort_at_deadline'), value_type=bool)}],
                   output='screen', emulate_tty=True)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map()),
        DeclareLaunchArgument('enable_motion', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('short_push_test', default_value='false'),
        DeclareLaunchArgument('abort_at_deadline', default_value='false'),
        DeclareLaunchArgument('order', default_value='green,red,blue'),
        OpaqueFunction(function=preflight),
        nav2, mission,
    ])
