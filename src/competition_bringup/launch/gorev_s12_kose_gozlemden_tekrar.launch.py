"""gorev_s12_kose_gozlemden_tekrar: gorev_s04_hizli_nav2 hizlari + guvenilirlik duzeltmeleri (6 Aralik 2026)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition


def generate_launch_description():
    share = Path(get_package_share_directory('competition_bringup'))
    params = str(share / 'config/nav2_saved_map.yaml')
    common = {'use_sim_time': True}

    arena = GroupAction(actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/competition.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': 'false'}.items())])
    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', str(share / 'rviz/competition_nav2_clear.rviz')],
                parameters=[common], condition=IfCondition(LaunchConfiguration('rviz')))

    def server(package, name, overrides=None, drive=False):
        return Node(package=package, executable=name, name=name, output='screen',
                    parameters=[params, overrides or common],
                    remappings=[('cmd_vel', '/nav2_cmd_vel')] if drive else [])

    amcl = LifecycleNode(package='nav2_amcl', executable='amcl', name='amcl',
                         namespace='', parameters=[params], output='screen')
    seed = Node(package='competition_bringup', executable='initialize_amcl_pose.py',
                parameters=[common], output='screen')
    lifecycle = ['map_server', 'amcl', 'planner_server', 'controller_server',
                 'behavior_server', 'bt_navigator']
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        arena, rviz,
        RegisterEventHandler(OnStateTransition(target_lifecycle_node=amcl,
                                               goal_state='active', entities=[seed])),
        server('nav2_map_server', 'map_server',
               {'yaml_filename': str(share / 'config/phase5b_nav2_map.yaml')}),
        amcl,
        server('nav2_planner', 'planner_server'),
        server('nav2_controller', 'controller_server', {
            'FollowPath.desired_linear_vel': 0.64,
            'FollowPath.use_velocity_scaled_lookahead_dist': True,
            'FollowPath.min_lookahead_dist': 0.24,
            'FollowPath.max_lookahead_dist': 0.50,
            'FollowPath.lookahead_time': 0.85,
            'FollowPath.rotate_to_heading_min_angle': 0.78,
            'FollowPath.rotate_to_heading_angular_vel': 1.18,
            'FollowPath.regulated_linear_scaling_min_speed': 0.09,
            'FollowPath.use_collision_detection': True,
            'goal_checker.xy_goal_tolerance': 0.10,
            'progress_checker.movement_time_allowance': 10.0}, drive=True),
        server('nav2_behaviors', 'behavior_server', drive=True),
        server('nav2_bt_navigator', 'bt_navigator'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_nav2', parameters=[common, {'autostart': True,
             'bond_timeout': 20.0, 'node_names': lifecycle}], output='screen'),
        Node(package='competition_bringup', executable='cube_detector_competition_final_v4.py',
             parameters=[common], output='screen'),
        Node(package='competition_bringup', executable='gorev_s12_kose_gozlemden_tekrar.py',
             name='gorev_s12_kose_gozlemden_tekrar',
             parameters=[common, {'through_poses_tree': str(share / 'config/through_poses_v4.xml')}],
             output='screen', emulate_tty=True),
    ])
