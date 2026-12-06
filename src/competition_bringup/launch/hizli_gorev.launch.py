"""Teslim gorevi: hizli surum (iclalversion16). Gazebo varsayilan olarak acik, RViz kapali (rviz:=true ile acilir).

    ros2 launch competition_bringup hizli_gorev.launch.py
    ros2 launch competition_bringup hizli_gorev.launch.py gui:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('competition_bringup'))
    task = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/competition_task_iclalversion16.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'rviz': LaunchConfiguration('rviz')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        task,
    ])
