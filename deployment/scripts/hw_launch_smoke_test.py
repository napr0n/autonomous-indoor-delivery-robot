#!/usr/bin/env python3
"""Smoke test of robot_navigation.launch.py with SYNTHETIC sensors (no robot, no motors).

Brings up the full hardware launch on an isolated ROS_DOMAIN_ID with fake vendor interfaces
(static odom->base_footprint->base_link TF, a constant 1 m /scan in laser_frame, /odom) and
checks: lifecycle activation, /navigate_to_pose available, the motion gate defaults to
blocking, a gate-requiring mission is refused, and while Nav2 actively commands velocity for a
goal, /cmd_vel carries only zeros. Requires the deployment packages to be built and sourced:
    ROS_DOMAIN_ID=78 python3 deployment/scripts/hw_launch_smoke_test.py --output report.json
This checks software wiring only; it says nothing about the physical robot.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path)
    p.add_argument('--log', type=Path, default=Path('hw_launch_smoke_test.log'))
    a = p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') in (None, '', '0'):
        sys.exit('Set an isolated ROS_DOMAIN_ID (e.g. 78).')
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    import math

    results = []

    def check(name, ok, detail=''):
        results.append(dict(check=name, ok=bool(ok), detail=str(detail)))
        print(f'{"PASS" if ok else "FAIL"}  {name} {detail}', flush=True)

    log = a.log.open('w')
    procs = []

    def start(cmd):
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(proc)
        return proc

    start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'odom', '--child-frame-id', 'base_footprint'])
    start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--z', '0.05', '--frame-id', 'base_footprint',
           '--child-frame-id', 'base_link'])
    start(['ros2', 'launch', 'team13_robot_bringup', 'robot_navigation.launch.py'])
    rclpy.init()
    node = rclpy.create_node('hw_launch_smoke_test')
    scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    cmd_out, cmd_nav, gate = [], [], {}
    node.create_subscription(Twist, '/cmd_vel', lambda m: cmd_out.append((m.linear.x, m.angular.z)), 50)
    node.create_subscription(Twist, '/cmd_vel_nav_smoothed', lambda m: cmd_nav.append((m.linear.x, m.angular.z)), 50)
    node.create_subscription(String, '/team13/motion_gate/status', lambda m: gate.update(json.loads(m.data)), 10)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            s = LaserScan()
            s.header.frame_id = 'laser_frame'
            s.header.stamp = node.get_clock().now().to_msg()
            s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi - math.radians(1), math.radians(1)
            s.range_min, s.range_max = 0.12, 8.0
            s.ranges = [1.0] * 360
            scan_pub.publish(s)
            o = Odometry()
            o.header.frame_id, o.child_frame_id = 'odom', 'base_footprint'
            o.header.stamp = s.header.stamp
            o.pose.pose.orientation.w = 1.0
            odom_pub.publish(o)
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        deadline = time.monotonic() + 90
        active = False
        while time.monotonic() < deadline and not active:
            pump(2.0)
            active = a.log.read_text(errors='replace').count('Managed nodes are active') >= 2
        check('lifecycle: localization and navigation active', active)
        actions = subprocess.run(['ros2', 'action', 'list'], capture_output=True, text=True, timeout=30).stdout
        check('/navigate_to_pose available', '/navigate_to_pose' in actions)
        pump(2.0)
        check('motion gate blocks by default', gate.get('motion_permitted') is False, gate.get('reason'))
        refused = subprocess.run(['ros2', 'run', 'team13_mission_control', 'team13_goto', '--require-motion-gate',
                                  '--server-wait', '20', 'Hallway'], capture_output=True, text=True, timeout=60)
        check('gate-requiring mission refused locally', refused.returncode == 3,
              (refused.stderr.strip().splitlines() or [''])[-1])
        goto = subprocess.Popen(['ros2', 'run', 'team13_mission_control', 'team13_goto', '--server-wait', '20',
                                 '--timeout', '15', 'Hallway'], stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        procs.append(goto)
        cmd_out.clear()
        cmd_nav.clear()
        pump(12.0)
        nonzero_nav = [c for c in cmd_nav if c != (0.0, 0.0)]
        nonzero_out = [c for c in cmd_out if c != (0.0, 0.0)]
        check('Nav2 commanded motion for the goal', len(nonzero_nav) > 0, f'{len(nonzero_nav)} non-zero commands')
        check('/cmd_vel carried only zeros (gate not authorized)', not nonzero_out and len(cmd_out) > 0,
              f'{len(cmd_out)} messages on /cmd_vel, {len(nonzero_out)} non-zero')
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in procs:
            try:
                proc.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()
        log.close()
    failed = [r for r in results if not r['ok']]
    report = dict(results=results, overall='PASS' if not failed else 'FAIL',
                  note='Synthetic sensors and TF on an isolated ROS domain; software wiring only, not a hardware test.')
    if a.output:
        a.output.write_text(json.dumps(report, indent=2) + '\n')
    print(report['overall'])
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
