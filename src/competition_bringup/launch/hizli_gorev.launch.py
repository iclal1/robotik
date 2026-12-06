"""Teslim gorevi: hizli surum (iclalversion13). Gazebo ve RViz varsayilan olarak acik.

    ros2 launch competition_bringup hizli_gorev.launch.py
    ros2 launch competition_bringup hizli_gorev.launch.py gui:=false rviz:=false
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
        PythonLaunchDescriptionSource(str(share / 'launch/competition_task_iclalversion13.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'rviz': LaunchConfiguration('rviz')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        task,
    ])
