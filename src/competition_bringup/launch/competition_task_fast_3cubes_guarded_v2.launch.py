"""Full three-cube Fortress trial using the current saved-map Nav2 bringup."""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Works from the source filename, a symlink install, or an installed
    # launch file in this workspace. The Python task stays in the source tree.
    package = Path('src/competition_bringup')
    script = package / 'scripts/cube_pusher_fast_3cubes_guarded_v2.py'
    candidates = (*Path(__file__).resolve().parents,
                  *Path(get_package_share_directory('competition_bringup')).resolve().parents)
    root = next((parent for parent in candidates if (parent / script).is_file()), None)
    if root is None:
        raise RuntimeError(f'Cannot locate {script}; this launcher needs the workspace source tree')

    enabled = LaunchConfiguration('enable_motion')
    # Include only Nav2 bringup. It already starts the simulation, one
    # autostart lifecycle manager, one supervisor and the final cmd_vel_guard.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root / package / 'launch/competition_nav2_contact_v2.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'use_sim_time': 'true',
            'start_navigation': 'true',
            'enable_motion': enabled,
            'enable_controlled_contact': enabled,
            'supervisor_command_topic': '/competition/task_command',
        }.items())
    task = ExecuteProcess(
        cmd=[sys.executable, str(root / script), '--ros-args',
             '-r', '__node:=cube_pusher_fast_3cubes_guarded_v2',
             '-p', 'use_sim_time:=true',
             '-p', ['short_push_test:=', LaunchConfiguration('short_push_test')]],
        name='guarded_three_cube_trial', output='screen', emulate_tty=True,
        condition=IfCondition(enabled))

    def trial_exited(event, context):
        if context.is_shutdown:
            return []
        return [Shutdown(reason=f'Three-cube task exited with code {event.returncode}')]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_motion', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('short_push_test', default_value='false', choices=['false'],
                              description='Full seven-segment mission only'),
        RegisterEventHandler(OnProcessExit(target_action=task, on_exit=trial_exited)),
        nav2, task,
    ])
