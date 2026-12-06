"""SEPARATE guarded launcher for the Claude-inspired trial (never starts original).

Fail-safe defaults: enable_motion:=false, short_push_test:=true.
The current supervisor is the ONLY publisher to /cmd_vel. No guard bypasses.

This launcher runs the source Python file directly, so CMakeLists.txt and
existing installed executables do not need modification for the trial.
"""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[3]
TRIAL_SCRIPT = ROOT / 'src/competition_bringup/scripts/cube_pusher_claude_guarded.py'
MAP_REL = 'maps/competition_mapping/20261125T103259Z_572d1928/map.yaml'


def default_map():
    roots = [ROOT, Path(get_package_prefix('competition_bringup')).resolve().parents[1]]
    for root in roots:
        if (root / MAP_REL).is_file():
            return str(root / MAP_REL)
    return str(roots[-1] / MAP_REL)


def generate_launch_description():
    if not TRIAL_SCRIPT.is_file():
        raise RuntimeError('Optimized trial file is missing: ' + str(TRIAL_SCRIPT))

    bringup = Path(get_package_share_directory('competition_bringup'))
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

    # Explicit *source* script: CMakeLists.txt and the original pusher stay
    # untouched. The supervisor still receives candidate /task_command only.
    trial = ExecuteProcess(
        cmd=[
            sys.executable,
            str(TRIAL_SCRIPT),
            '--ros-args',
            '-p', 'use_sim_time:=true',
            '-p', ['order:=', LaunchConfiguration('order')],
            '-p', ['short_push_test:=', LaunchConfiguration('short_push_test')],
            '-p', ['start_delay_sec:=', LaunchConfiguration('start_delay_sec')],
            '-p', ['nav_stall_sec:=', LaunchConfiguration('nav_stall_sec')],
        ],
        condition=IfCondition(LaunchConfiguration('enable_motion')),
        output='screen',
        emulate_tty=True)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map()),
        DeclareLaunchArgument('enable_motion', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('short_push_test', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('order', default_value='green,red,blue'),
        DeclareLaunchArgument('start_delay_sec', default_value='2.0'),
        DeclareLaunchArgument('nav_stall_sec', default_value='25.0'),
        nav2, trial,
    ])
