"""Serve a saved occupancy map; configure and activate via ROS lifecycle CLI."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('team13_simulation'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'office_first_map.yaml')),
        # Wall time allows map-only inspection without Gazebo or /clock.
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen', parameters=[{
                'yaml_filename': LaunchConfiguration('map'),
                'frame_id': 'map', 'topic_name': 'map',
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
        Node(
            package='rviz2', executable='rviz2', name='saved_map_rviz', output='screen',
            arguments=['-d', str(share / 'rviz' / 'saved_map.rviz')],
            parameters=[{'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
