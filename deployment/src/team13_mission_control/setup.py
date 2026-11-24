from glob import glob
from setuptools import setup

package_name = 'team13_mission_control'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ronaldo Napoles',
    maintainer_email='maintainer@example.com',
    description='Named-destination mission control adapter for Nav2 NavigateToPose.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'team13_goto = team13_mission_control.cli:goto_main',
        'team13_destinations = team13_mission_control.cli:destinations_main',
        'team13_mission_panel = team13_mission_control.test_panel:main',
    ]},
)
