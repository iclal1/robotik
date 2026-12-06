"""COMPLETE three-cube race (green/red/blue) with guarded contact.

Commands are vetted by exactly one nav2_safety_supervisor (the isolated race
variant) before entering cmd_vel_guard. Not a short-push demo.

The faster 0.10m/s controlled-contact speed is EXPERIMENTAL, not validated by
simulation; use only in a supervised Gazebo trial and inspect the logs.
"""
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

MAP_REL = 'maps/competition_mapping/20261125T103259Z_572d1928/map.yaml'


def root():
    candidates = [Path(__file__).resolve().parents[3],
                  Path(get_package_prefix('competition_bringup')).resolve().parents[1]]
    for p in candidates:
        if (p/'src/competition_bringup/scripts/cube_pusher_race_full_v2.py').is_file():
            return p
    raise RuntimeError('Full mission source script is not installed in src/competition_bringup/scripts')


def default_map():
    source_root = root()
    result = source_root / MAP_REL
    if not result.is_file():
        raise RuntimeError('Original saved map not found: ' + str(result))
    return str(result)


def generate_launch_description():
    source_root = root()
    script = source_root/'src/competition_bringup/scripts/cube_pusher_race_full_v2.py'
    race_supervisor = source_root/'src/competition_bringup/scripts/nav2_safety_supervisor_race.py'
    race_contact = source_root/'src/competition_bringup/scripts/contact_control_race.py'
    for path in (script, race_supervisor, race_contact):
        if not path.is_file():
            raise RuntimeError('Missing race source: '+str(path))
    share = Path(get_package_share_directory('competition_bringup'))
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share/'launch/competition_nav2_race.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'map': LaunchConfiguration('map'),
            'enable_motion': LaunchConfiguration('enable_motion'),
            'enable_controlled_contact': LaunchConfiguration('enable_motion'),
            'supervisor_command_topic': '/competition/task_command',
        }.items())
    mission = ExecuteProcess(
        cmd=[sys.executable, str(script), '--ros-args',
             '-p', 'use_sim_time:=true',
             '-p', 'order:=green,red,blue',
             '-p', 'short_push_test:=false',
             '-p', 'start_delay_sec:=0.5',
             '-p', 'nav_stall_sec:=25.0'],
        condition=IfCondition(LaunchConfiguration('enable_motion')),
        output='screen', emulate_tty=True)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('enable_motion', default_value='false',
                              choices=['true','false']),
        DeclareLaunchArgument('map', default_value=default_map()),
        nav2, mission,
    ])
