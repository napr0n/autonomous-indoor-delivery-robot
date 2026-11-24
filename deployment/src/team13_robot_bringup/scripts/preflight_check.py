#!/usr/bin/env python3
"""Read-only hardware preflight: checks robot interfaces WITHOUT publishing anything.

Run inside the robot's ROS 2 Humble environment after the vendor drivers start:
    ros2 run team13_robot_bringup preflight_check.py [--duration 5] [--expect-navigation]
              [--output report.json]

Checks environment (ROS_DISTRO, ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY, RMW), topic types and
publishers (/scan, /odom, /odom_raw, /imu, /imu/data, /cmd_vel), message rates and frames,
LaserScan limits, the TF chain odom -> base_footprint -> base_link -> <scan frame>, duplicate
TF parents, and (with --expect-navigation) map -> base_footprint and the motion-gate status.
It never commands the motors. A PASS here does not authorize motion.
"""
import argparse
from collections import defaultdict
import json
import os
from pathlib import Path
import sys
import time

EXPECTED = {
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/odom': 'nav_msgs/msg/Odometry',
    '/odom_raw': 'nav_msgs/msg/Odometry',
    '/imu': 'sensor_msgs/msg/Imu',
    '/imu/data': 'sensor_msgs/msg/Imu',
    '/cmd_vel': 'geometry_msgs/msg/Twist',
}
MIN_RATE = {'/scan': 5.0, '/odom': 10.0, '/odom_raw': 10.0, '/imu': 10.0, '/imu/data': 10.0}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--duration', type=float, default=5.0, help='seconds of sampling')
    p.add_argument('--expect-navigation', action='store_true', help='also require map->base_footprint and gate')
    p.add_argument('--base-frame', default='base_footprint')
    p.add_argument('--output', type=Path)
    a = p.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from rclpy.time import Time
    from rosidl_runtime_py.utilities import get_message
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener
    from std_msgs.msg import String

    results = []

    def record(level, check, detail):
        results.append(dict(level=level, check=check, detail=detail))
        print(f'{level:4s}  {check}: {detail}', flush=True)

    env = {k: os.environ.get(k) for k in ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION')}
    record('PASS' if env['ROS_DISTRO'] == 'humble' else 'FAIL', 'ROS_DISTRO', env['ROS_DISTRO'])
    record('INFO', 'ROS_DOMAIN_ID', f'{env["ROS_DOMAIN_ID"]} (vendor default 20; must match board, robot and laptop)')
    record('WARN' if env['ROS_LOCALHOST_ONLY'] == '1' else 'PASS', 'ROS_LOCALHOST_ONLY',
           f'{env["ROS_LOCALHOST_ONLY"]} (must not be 1 for laptop communication)')
    record('INFO', 'RMW_IMPLEMENTATION', f'{env["RMW_IMPLEMENTATION"] or "default (rmw_fastrtps_cpp in Humble)"}; '
                                         'use the same RMW on robot and laptop')

    rclpy.init()
    node = rclpy.create_node('team13_preflight_readonly')
    buffer = Buffer()
    TransformListener(buffer, node)
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    topics = dict(node.get_topic_names_and_types())
    stats = defaultdict(lambda: dict(count=0, first=None, last=None, sample=None))
    edges = defaultdict(set)
    gate = {}

    def counter(name):
        def cb(msg):
            s = stats[name]
            now = time.monotonic()
            s['count'] += 1
            s['first'] = s['first'] or now
            s['last'] = now
            s['sample'] = msg
        return cb

    for name, expected in EXPECTED.items():
        types = topics.get(name)
        if not types:
            record('WARN' if name in ('/odom_raw', '/imu', '/imu/data') else 'FAIL', f'topic {name}', 'not present')
            continue
        record('PASS' if expected in types else 'FAIL', f'topic {name}', f'types {types}')
        pubs = node.get_publishers_info_by_topic(name)
        record('INFO', f'publishers {name}', [f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in pubs])
        if name == '/cmd_vel':
            if len(pubs) > 1:
                record('WARN', 'cmd_vel publishers', 'more than one publisher: teleop/vendor tools and Nav2 '
                                                     'may fight; stop the others before motion tests')
            continue
        node.create_subscription(get_message(expected), name, counter(name), qos_profile_sensor_data)

    def tf_cb(static):
        def cb(msg):
            for t in msg.transforms:
                edges[t.child_frame_id].add((t.header.frame_id, static))
        return cb
    node.create_subscription(TFMessage, '/tf', tf_cb(False), 50)
    node.create_subscription(TFMessage, '/tf_static', tf_cb(True), QoSProfile(
        depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, '/team13/motion_gate/status', lambda m: gate.update(json.loads(m.data)), 5)
    end = time.monotonic() + a.duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    for name, s in stats.items():
        span = (s['last'] - s['first']) if s['count'] > 1 else 0
        rate = (s['count'] - 1) / span if span > 0 else 0.0
        level = 'PASS' if rate >= MIN_RATE.get(name, 0) else 'FAIL'
        record(level, f'rate {name}', f'{rate:.1f} Hz over {s["count"]} messages (minimum {MIN_RATE.get(name)})')
        msg = s['sample']
        if msg is None:
            continue
        if name == '/scan':
            valid = sum(1 for r in msg.ranges if msg.range_min < r < msg.range_max)
            record('INFO', 'scan geometry', dict(frame_id=msg.header.frame_id, angle_min=round(msg.angle_min, 4),
                                                 angle_max=round(msg.angle_max, 4),
                                                 angle_increment=round(msg.angle_increment, 5), beams=len(msg.ranges),
                                                 range_min=msg.range_min, range_max=msg.range_max,
                                                 valid_fraction=round(valid / max(len(msg.ranges), 1), 3)))
        elif name in ('/odom', '/odom_raw'):
            record('INFO', f'{name} frames', f'{msg.header.frame_id} -> {msg.child_frame_id}')
    scan_frame = stats['/scan']['sample'].header.frame_id if stats['/scan']['sample'] else 'laser_frame'
    chain = [('odom', a.base_frame), (a.base_frame, 'base_link'), ('base_link', scan_frame)]
    if a.expect_navigation:
        chain.insert(0, ('map', 'odom'))
    for parent, child in chain:
        try:
            buffer.lookup_transform(parent, child, Time())
            record('PASS', f'TF {parent} -> {child}', 'available')
        except Exception as error:
            record('FAIL', f'TF {parent} -> {child}', str(error).splitlines()[0])
    for child, parents in edges.items():
        names = {parent for parent, _ in parents}
        if len(names) > 1:
            record('FAIL', f'TF parents of {child}', f'multiple parents {sorted(names)}')
    if a.expect_navigation:
        record('PASS' if gate else 'FAIL', 'motion gate status',
               gate.get('reason', 'no /team13/motion_gate/status message') if gate else 'not received')
    node.destroy_node()
    rclpy.shutdown()
    failed = [r for r in results if r['level'] == 'FAIL']
    summary = dict(time=time.strftime('%Y-%m-%dT%H:%M:%S%z'), environment=env, results=results,
                   overall='FAIL' if failed else 'PASS',
                   note='Read-only check. PASS does not authorize motion; follow HARDWARE_VALIDATION_GUIDE.md.')
    if a.output:
        a.output.write_text(json.dumps(summary, indent=2, default=str) + '\n')
    print(f'OVERALL: {summary["overall"]} ({len(failed)} failures). No commands were published.')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
