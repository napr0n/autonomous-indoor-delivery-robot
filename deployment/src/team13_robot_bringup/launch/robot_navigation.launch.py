"""Hardware navigation for the Yahboom MicroROS Pi5: saved map + AMCL + Nav2 + motion gate.

Real time (use_sim_time false), no Gazebo, no simulator ground truth. Starts:
  map_server + AMCL (installed nav2_bringup localization_launch.py), Nav2 controller/planner/
  behavior/bt_navigator/velocity_smoother with the validated controller settings, the
  base_link -> laser_frame static transform (vendor value, PROVISIONAL), and motion_gate.

Velocity path:  controller/behaviors -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_nav_smoothed
                -> motion_gate -> /cmd_vel (vendor micro-ROS board)

Defaults keep the robot from driving: allow_motion:=false. The vendor drivers (micro-ROS
agent, robot_localization EKF, IMU filter, robot description) are started separately with
the vendor procedure, or with start_vendor_bringup:=true where yahboomcar_bringup exists.
"""
import math
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration as C
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


class FloatLaunchValue(Substitution):
    """Keep whole-number CLI poses (e.g. initial_x:=1) typed as doubles for AMCL."""

    def __init__(self, name):
        super().__init__()
        self.name = name

    def perform(self, context):
        value = float(C(self.name).perform(context))
        if not math.isfinite(value):
            raise ValueError(f'{self.name} must be finite')
        return repr(value)


def generate_launch_description():
    share = Path(get_package_share_directory('team13_robot_bringup'))
    bringup = Path(get_package_share_directory('nav2_bringup'))
    rewritten = RewrittenYaml(
        source_file=C('params_file'),
        param_rewrites={'set_initial_pose': C('set_initial_pose'),
                        'amcl.ros__parameters.initial_pose.x': FloatLaunchValue('initial_x'),
                        'amcl.ros__parameters.initial_pose.y': FloatLaunchValue('initial_y'),
                        'amcl.ros__parameters.initial_pose.yaw': FloatLaunchValue('initial_yaw')},
        convert_types=True)
    params = ParameterFile(rewritten, allow_substs=True)
    nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
    navigation = []
    for package, executable in [('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
                                ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator'),
                                ('nav2_velocity_smoother', 'velocity_smoother')]:
        remappings = []
        if executable in ('controller_server', 'behavior_server'):
            remappings = [('cmd_vel', '/cmd_vel_nav')]
        elif executable == 'velocity_smoother':
            remappings = [('cmd_vel', '/cmd_vel_nav'), ('cmd_vel_smoothed', '/cmd_vel_nav_smoothed')]
        parameters = [params]
        if executable == 'bt_navigator':
            parameters.append({'default_nav_to_pose_bt_xml': C('nav_to_pose_bt_xml')})
        navigation.append(Node(package=package, executable=executable, name=executable, output='screen',
                               parameters=parameters, remappings=remappings))
    navigation.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                           name='lifecycle_manager_navigation', output='screen',
                           parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': nodes,
                                        'bond_timeout': 4.0}]))
    navigation.append(Node(
        package='team13_robot_bringup', executable='motion_gate.py', name='motion_gate', output='screen',
        remappings=[('cmd_vel_in', '/cmd_vel_nav_smoothed'), ('cmd_vel_out', '/cmd_vel')],
        parameters=[{'use_sim_time': False, 'allow_motion': C('allow_motion'),
                     'require_operator_heartbeat': C('require_operator_heartbeat'),
                     'max_linear': C('gate_max_linear'), 'max_angular': C('gate_max_angular'),
                     'base_frame': 'base_footprint'}]))

    try:
        vendor = Path(get_package_share_directory('yahboomcar_bringup')) / 'launch/yahboomcar_bringup_launch.py'
        vendor_action = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(vendor)),
                                                 condition=IfCondition(C('start_vendor_bringup')))
    except PackageNotFoundError:
        vendor_action = LogInfo(msg='yahboomcar_bringup not found: start the vendor drivers separately.',
                                condition=IfCondition(C('start_vendor_bringup')))

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(share / 'maps/office_explored_20261123.yaml'),
                              description='Validated simulation-generated map (do not edit for temporary obstacles).'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/nav2_hardware.yaml')),
        DeclareLaunchArgument('nav_to_pose_bt_xml',
                              default_value=str(share / 'behavior_trees/navigate_to_pose_hw_no_motion_recovery.xml'),
                              description='Replanning tree without Spin/BackUp recoveries (not yet reviewed on hardware).'),
        DeclareLaunchArgument('set_initial_pose', default_value='true',
                              description='Robot placed on the Home floor mark facing +x. Verify alignment in RViz.'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('localization_only', default_value='false',
                              description='map_server + AMCL only (commissioning alignment checks).'),
        DeclareLaunchArgument('allow_motion', default_value='false',
                              description='Set true ONLY after the commissioning checklist passes; runtime '
                                          'authorization is still required.'),
        DeclareLaunchArgument('require_operator_heartbeat', default_value='true',
                              description='Stop when the operator interface heartbeat is lost.'),
        DeclareLaunchArgument('gate_max_linear', default_value='0.10',
                              description='Gate clamp (m/s); Nav2 itself is limited to 0.06 m/s.'),
        DeclareLaunchArgument('gate_max_angular', default_value='0.40',
                              description='Gate clamp (rad/s); Nav2 itself is limited to 0.35 rad/s.'),
        DeclareLaunchArgument('publish_lidar_tf', default_value='true',
                              description='Publish base_link -> laser_frame (vendor navigation launch value).'),
        DeclareLaunchArgument('lidar_x', default_value='-0.0046412', description='PROVISIONAL vendor value (m)'),
        DeclareLaunchArgument('lidar_y', default_value='0.0', description='PROVISIONAL vendor value (m)'),
        DeclareLaunchArgument('lidar_z', default_value='0.094079', description='PROVISIONAL vendor value (m)'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0',
                              description='PROVISIONAL: verify the scan points forward (rad).'),
        DeclareLaunchArgument('lidar_frame', default_value='laser_frame',
                              description='Must equal the /scan header frame_id.'),
        DeclareLaunchArgument('start_vendor_bringup', default_value='false',
                              description='Include yahboomcar_bringup_launch.py (EKF, IMU filter, description).'),
        vendor_action,
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_link_to_laser_frame',
             arguments=['--x', C('lidar_x'), '--y', C('lidar_y'), '--z', C('lidar_z'), '--yaw', C('lidar_yaw'),
                        '--pitch', '0', '--roll', '0', '--frame-id', 'base_link', '--child-frame-id',
                        C('lidar_frame')],
             condition=IfCondition(C('publish_lidar_tf'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/localization_launch.py')),
            launch_arguments={'namespace': '', 'map': C('map'), 'params_file': rewritten, 'use_sim_time': 'false',
                              'autostart': 'true', 'use_composition': 'False', 'use_respawn': 'False'}.items()),
        GroupAction(actions=navigation, condition=UnlessCondition(C('localization_only'))),
    ])
