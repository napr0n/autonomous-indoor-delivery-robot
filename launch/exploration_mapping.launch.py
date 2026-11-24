"""Yahboom live SLAM + Nav2; no AMCL, map loader, or autonomous goal source."""
from pathlib import Path
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


class FloatLaunchValue(Substitution):
    """Keep whole-number CLI values typed as doubles (same as navigation.launch.py)."""
    def __init__(self, name):
        super().__init__()
        self.name = name

    def perform(self, context):
        value = float(LaunchConfiguration(self.name).perform(context))
        if not math.isfinite(value):
            raise ValueError(f'{self.name} must be finite')
        return repr(value)


def generate_launch_description():
    share = Path(get_package_share_directory('team13_simulation'))
    # Both files are passed to Nav2 and its child costmaps. The small overlay
    # adds parameters absent from Humble RewrittenYaml's replacement-only API.
    params = [str(share / 'config/nav2_office.yaml'),
              str(share / 'config/nav2_exploration_overlay.yaml')]
    nodes = []
    names = []
    for package, name in [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
    ]:
        names.append(name)
        remaps = []
        if name in ('controller_server', 'behavior_server'):
            remaps = [('cmd_vel', '/cmd_vel_nav')]
        elif name == 'velocity_smoother':
            remaps = [('cmd_vel', '/cmd_vel_nav'), ('cmd_vel_smoothed', '/cmd_vel')]
        if name == 'controller_server':
            # Same switch and overlay as saved-map mode; false restores plain DWB.
            shim = LaunchConfiguration('rotation_shim')
            nodes.append(Node(package=package, executable=name, name=name, output='screen',
                              parameters=params+[
                                  str(share / 'config/nav2_rotation_shim_overlay.yaml'),
                                  {'FollowPath.forward_prune_distance':
                                   FloatLaunchValue('dwb_forward_prune_distance')}],
                              remappings=remaps, condition=IfCondition(shim)))
            nodes.append(Node(package=package, executable=name, name=name, output='screen',
                              parameters=params, remappings=remaps, condition=UnlessCondition(shim)))
            continue
        extra = [{'default_server_timeout': LaunchConfiguration('bt_server_timeout_ms')}] \
            if name == 'bt_navigator' else []
        nodes.append(Node(package=package, executable=name, name=name,
                          output='screen', parameters=params+extra, remappings=remaps))
    return LaunchDescription([
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rotation_shim', default_value='true',
                              description='Wrap the unchanged DWB controller in RotationShimController; '
                                          'false restores the original plain-DWB exploration controller.'),
        DeclareLaunchArgument(
            'bt_server_timeout_ms', default_value='100',
            description='bt_navigator default_server_timeout (integer ms, simulation time): how long a '
                        'BT action node waits for a server to acknowledge a goal before failing. '
                        '100 (2026-11-23) stops spurious failures/recoveries on the loaded VM; '
                        '20 (nav2_office.yaml / Nav2 default) reproduces the earlier behavior.'),
        DeclareLaunchArgument(
            'dwb_forward_prune_distance', default_value='0.5',
            description='Shim mode only: DWB forward_prune_distance (m). 0.5 keeps the '
                        'GoalDist/GoalAlign local goal before a doorway hairpin (2026-11-23); '
                        '2.0 (Humble default) reproduces the earlier behavior.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/gazebo_robot.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_gazebo')),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'world': str(share / 'worlds/office.world')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/mapping.launch.py')),
            launch_arguments={'rviz': 'false'}.items()),
        *nodes,
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': names}]),
        Node(package='rviz2', executable='rviz2', name='exploration_rviz',
             arguments=['-d', str(share / 'rviz/navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
