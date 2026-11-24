"""Run online SLAM and an optional RViz view alongside an existing Gazebo launch."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('team13_simulation'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_params_file', default_value=str(share / 'config' / 'slam_toolbox.yaml'),
            description='SLAM Toolbox parameter file.'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Open the lightweight mapping view.'),
        # Humble's online_async_launch.py starts this executable directly.
        # It configures mapping internally; no external lifecycle manager is needed.
        Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': True}],
        ),
        Node(
            package='rviz2', executable='rviz2', name='mapping_rviz', output='screen',
            arguments=['-d', str(share / 'rviz' / 'mapping.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
