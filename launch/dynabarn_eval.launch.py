import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = get_package_share_directory('adaptive_dwa_planner')
    
    planner_type = LaunchConfiguration('planner_type')
    use_gpu = LaunchConfiguration('use_gpu')
    benchmark_duration = LaunchConfiguration('benchmark_duration')
    num_trials = LaunchConfiguration('num_trials')
    
    declare_planner_type_arg = DeclareLaunchArgument(
        'planner_type',
        default_value='adaptive_dwa_cpu',
        description='Planner type: smac_hybrid, theta_star, adaptive_dwa_cpu, adaptive_dwa_gpu'
    )
    
    declare_use_gpu_arg = DeclareLaunchArgument(
        'use_gpu',
        default_value='false',
        description='Enable GPU acceleration'
    )
    
    declare_benchmark_duration_arg = DeclareLaunchArgument(
        'benchmark_duration',
        default_value='300',
        description='Benchmark duration in seconds'
    )
    
    declare_num_trials_arg = DeclareLaunchArgument(
        'num_trials',
        default_value='10',
        description='Number of benchmark trials'
    )
    
    benchmark_node = Node(
        package='adaptive_dwa_planner',
        executable='dynabarn_runner',
        name='dynabarn_benchmark',
        output='screen',
        parameters=[{
            'planner_type': planner_type,
            'use_gpu': use_gpu,
            'benchmark_duration': benchmark_duration,
            'num_trials': num_trials,
            'output_file': PathJoinSubstitution([pkg_share, 'results', f'{planner_type}_results.csv']),
        }]
    )
    
    return LaunchDescription([
        declare_planner_type_arg,
        declare_use_gpu_arg,
        declare_benchmark_duration_arg,
        declare_num_trials_arg,
        TimerAction(
            period=5.0,
            actions=[benchmark_node]
        ),
    ])
