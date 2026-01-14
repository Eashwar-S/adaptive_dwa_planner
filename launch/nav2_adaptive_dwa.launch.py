import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = get_package_share_directory('adaptive_dwa_planner')
    
    nav2_config_path = LaunchConfiguration('nav2_config')
    robot_model = LaunchConfiguration('robot_model')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_respawn = LaunchConfiguration('use_respawn')
    
    declare_nav2_config_arg = DeclareLaunchArgument(
        'nav2_config',
        default_value=PathJoinSubstitution([FindPackageShare('adaptive_dwa_planner'), 'config', 'turtlebot.yaml']),
        description='Full path to nav2 config file'
    )
    
    declare_robot_model_arg = DeclareLaunchArgument(
        'robot_model',
        default_value='turtlebot3',
        description='Robot model (turtlebot3, jackal, car)'
    )
    
    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack'
    )
    
    declare_use_respawn_arg = DeclareLaunchArgument(
        'use_respawn',
        default_value='false',
        description='Whether to respawn if a node crashes'
    )
    
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    ]
    
    bringup_cmd_group = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py']),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': nav2_config_path,
            'map_subscribe_transient_local': 'true',
        }.items()
    )
    
    return LaunchDescription([
        declare_nav2_config_arg,
        declare_robot_model_arg,
        declare_use_sim_time_arg,
        declare_autostart_arg,
        declare_use_respawn_arg,
        bringup_cmd_group,
    ])
