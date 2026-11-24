"""Spawn the Yahboom robot with differential drive, 2D LiDAR, and simulated TF."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def gazebo_description(vendor_share):
    """Adapt an in-memory copy; never write into yahboomcar_description."""
    robot = ET.parse(vendor_share / 'urdf' / 'MicroROS.urdf').getroot()
    # Bounds measured from the vendor STL vertices, in each link's frame.
    boxes = {
        'base_link': ('0.00195 0 0.00424', '0.1651 0.133 0.07748'),
        'imu_Link': ('-0.030407 0.0000001 0.00354', '0.087813 0.056 0.019'),
        'radar_Link': ('0.00000003 0 -0.0165', '0.037701 0.0375 0.033'),
        'jq1_Link': ('0.007506 -0.003472 0.017182', '0.04014 0.044045 0.041565'),
        'jq2_Link': ('0.010004 -0.000149 0.002889', '0.056202 0.057783 0.042364'),
    }
    for mesh in robot.iter('mesh'):
        uri = mesh.get('filename')
        prefix = 'package://yahboomcar_description/'
        if not uri.startswith(prefix):
            raise ValueError(f'Unexpected vendor mesh URI: {uri}')
        mesh_path = vendor_share / uri[len(prefix):]
        if not mesh_path.is_file():
            raise FileNotFoundError(mesh_path)
        mesh.set('filename', mesh_path.as_uri())
    for link in robot.findall('link'):
        for collision in link.findall('collision'):
            link.remove(collision)
        collision = ET.SubElement(link, 'collision')
        geometry = ET.SubElement(collision, 'geometry')
        if link.get('name') in boxes:
            center, size = boxes[link.get('name')]
            ET.SubElement(collision, 'origin', xyz=center, rpy='0 0 0')
            ET.SubElement(geometry, 'box', size=size)
        else:
            # Cylinder axis is local Z; rotate onto the vendor wheel's Y axis.
            center_y = '0.00175' if link.get('name') in ('yq_Link', 'yh_Link') else '-0.00175'
            ET.SubElement(collision, 'origin', xyz=f'0 {center_y} 0', rpy='1.5707963267948966 0 0')
            ET.SubElement(geometry, 'cylinder', radius='0.024', length='0.0215')
    wheel_pairs = [('zq_Joint', 'yq_Joint'), ('zh_Joint', 'yh_Joint')]
    wheel_names = {name for pair in wheel_pairs for name in pair}
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    for joint in robot.findall('joint'):
        if joint.get('name') in wheel_names:
            joint.set('type', 'continuous')
            # The plugin assumes identical positive rotation directions on both
            # sides. Vendor right-wheel axes point -Y, so normalize this copy.
            joint.find('axis').set('xyz', '0 1 0')
            ET.SubElement(joint, 'dynamics', damping='0.0001', friction='0.0')
            continue
        # Camera articulation is unnecessary for this motion milestone.
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics'):
            for element in joint.findall(tag):
                joint.remove(element)
    gazebo = ET.SubElement(robot, 'gazebo')
    ET.SubElement(gazebo, 'selfCollide').text = 'false'
    ET.SubElement(gazebo, 'static').text = 'false'
    drive = ET.SubElement(gazebo, 'plugin', name='yahboom_drive',
                          filename='libgazebo_ros_diff_drive.so')
    ros = ET.SubElement(drive, 'ros')
    ET.SubElement(ros, 'namespace').text = '/'
    ET.SubElement(ros, 'remapping').text = 'cmd_vel:=/cmd_vel'
    ET.SubElement(ros, 'remapping').text = 'odom:=/odom'
    ET.SubElement(drive, 'num_wheel_pairs').text = str(len(wheel_pairs))
    for left, right in wheel_pairs:
        ET.SubElement(drive, 'left_joint').text = left
        ET.SubElement(drive, 'right_joint').text = right
        left_y = float(joints[left].find('origin').get('xyz').split()[1])
        right_y = float(joints[right].find('origin').get('xyz').split()[1])
        ET.SubElement(drive, 'wheel_separation').text = str(left_y - right_y)
        ET.SubElement(drive, 'wheel_diameter').text = '0.048'
    for tag, value in {
        'update_rate': '50',
        'max_wheel_torque': '0.05',  # Nm per wheel
        'max_wheel_acceleration': '0.1',  # wheel surface speed, m/s^2
        'odometry_source': '1',  # WORLD: report actual body motion, including slip
        'publish_odom': 'true',
        'publish_odom_tf': 'true',
        'publish_wheel_tf': 'false',  # RSP owns these transforms
        'odometry_frame': 'odom',
        'robot_base_frame': 'base_link',
    }.items():
        ET.SubElement(drive, tag).text = value
    states = ET.SubElement(gazebo, 'plugin', name='yahboom_joint_states',
                           filename='libgazebo_ros_joint_state_publisher.so')
    ros = ET.SubElement(states, 'ros')
    ET.SubElement(ros, 'namespace').text = '/'
    ET.SubElement(ros, 'remapping').text = 'joint_states:=/joint_states'
    ET.SubElement(states, 'update_rate').text = '50'
    for left, right in wheel_pairs:
        ET.SubElement(states, 'joint_name').text = left
        ET.SubElement(states, 'joint_name').text = right
    # Reuse the vendor's fixed radar mount. Its origin is at the top of the
    # housing (collision extends downward), so the horizontal rays start clear.
    # Provisional settings; these are not verified physical LiDAR specifications.
    lidar = ET.SubElement(robot, 'gazebo', reference='radar_Link')
    lidar.append(ET.fromstring('''
      <sensor name="team13_lidar" type="ray">
        <pose>0 0 0 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>10</update_rate>
        <visualize>false</visualize>
        <ray>
          <scan>
            <horizontal>
              <samples>360</samples><resolution>1</resolution>
              <min_angle>-3.141592653589793</min_angle>
              <max_angle>3.141592653589793</max_angle>
            </horizontal>
            <vertical>
              <samples>1</samples><resolution>1</resolution>
              <min_angle>0</min_angle><max_angle>0</max_angle>
            </vertical>
          </scan>
          <range><min>0.10</min><max>12.0</max><resolution>0.01</resolution></range>
        </ray>
        <plugin name="team13_lidar_ros" filename="libgazebo_ros_ray_sensor.so">
          <ros><namespace>/</namespace><remapping>~/out:=/scan</remapping></ros>
          <output_type>sensor_msgs/LaserScan</output_type>
          <frame_name>radar_Link</frame_name>
        </plugin>
      </sensor>
    '''))
    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    vendor_share = Path(get_package_share_directory('yahboomcar_description'))
    simulation_share = Path(get_package_share_directory('team13_simulation'))
    gazebo_share = Path(get_package_share_directory('gazebo_ros'))
    description = gazebo_description(vendor_share)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Start Gazebo GUI.'),
        DeclareLaunchArgument(
            'world', default_value=str(simulation_share / 'worlds' / 'flat_ground.world'),
            description='Gazebo world; use lidar_test.world to check obstacle returns.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'gazebo.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'gui': LaunchConfiguration('gui'),
                'server_required': 'true',
            }.items(),
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': description, 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='gazebo_ros', executable='spawn_entity.py',
            arguments=['-entity', 'yahboom', '-topic', '/robot_description',
                       '-x', '0', '-y', '0', '-z', '0.04725', '-timeout', '60'],
            parameters=[{'use_sim_time': True}], output='screen',
        ),
    ])
