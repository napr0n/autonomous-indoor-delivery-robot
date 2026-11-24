"""Display the vendor MicroROS robot with the Team 13 RViz view."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    vendor_share = Path(get_package_share_directory('yahboomcar_description'))
    simulation_share = Path(get_package_share_directory('team13_simulation'))

    # The vendor description launch also supplies joint states and base_footprint TF.
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(vendor_share / 'launch' / 'description_launch.py')
        ),
        launch_arguments={'model': str(vendor_share / 'urdf' / 'MicroROS.urdf')}.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', str(simulation_share / 'rviz' / 'display_robot.rviz')],
        output='screen',
    )
    return LaunchDescription([description, rviz])
