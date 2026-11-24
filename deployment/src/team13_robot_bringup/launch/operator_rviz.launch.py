"""Operator laptop: RViz on the robot's map, scan, costmaps and plan (real time, no simulation)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('team13_robot_bringup'))
    return LaunchDescription([Node(
        package='rviz2', executable='rviz2', name='operator_rviz', output='screen',
        arguments=['-d', str(share / 'rviz/robot_navigation.rviz')],
        parameters=[{'use_sim_time': False}])])
