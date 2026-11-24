#!/usr/bin/env python3
"""Runtime smoke test of the motion_gate ROS node with SYNTHETIC inputs (no robot, no motors).

Starts motion_gate.py twice on an isolated ROS_DOMAIN_ID, publishes fake /scan, /odom and
heartbeat messages plus a Nav2-like command stream, and checks what the gate publishes on
/cmd_vel. Run from the repository with ROS 2 Humble sourced:
    ROS_DOMAIN_ID=77 python3 deployment/scripts/gate_smoke_test.py
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

GATE = Path(__file__).resolve().parents[1] / 'src/team13_robot_bringup/scripts/motion_gate.py'


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Empty, String
    from std_srvs.srv import SetBool

    if os.environ.get('ROS_DOMAIN_ID') in (None, '', '0'):
        sys.exit('Set an isolated ROS_DOMAIN_ID (e.g. 77) so no real robot or simulation is affected.')
    results = []

    def check(name, ok, detail=''):
        results.append(dict(check=name, ok=bool(ok), detail=detail))
        print(f'{"PASS" if ok else "FAIL"}  {name} {detail}', flush=True)

    rclpy.init()
    node = rclpy.create_node('gate_smoke_test')
    out, status = [], {}
    node.create_subscription(Twist, '/cmd_vel', lambda m: out.append((time.monotonic(), m.linear.x, m.angular.z)), 50)
    node.create_subscription(String, '/team13/motion_gate/status', lambda m: status.update(json.loads(m.data)), 10)
    cmd = node.create_publisher(Twist, '/cmd_vel_nav_smoothed', 10)
    scan = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    odom = node.create_publisher(Odometry, '/odom', 10)
    beat = node.create_publisher(Empty, '/team13/operator_heartbeat', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    client = node.create_client(SetBool, '/team13/motion_gate/authorize')

    def run(seconds, v=0.05, w=0.0, sensors=True, heartbeat=True, command=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if command:
                t = Twist()
                t.linear.x, t.angular.z = v, w
                cmd.publish(t)
            if sensors:
                scan.publish(LaserScan())
                odom.publish(Odometry())
            if heartbeat:
                beat.publish(Empty())
            rclpy.spin_once(node, timeout_sec=0.05)

    def authorize(value):
        while not client.wait_for_service(timeout_sec=1.0):
            rclpy.spin_once(node, timeout_sec=0.1)
        future = client.call_async(SetBool.Request(data=value))
        while not future.done():
            rclpy.spin_once(node, timeout_sec=0.05)
        return future.result()

    def start_gate(allow):
        return subprocess.Popen([sys.executable, str(GATE), '--ros-args', '-r', '__node:=motion_gate',
                                 '-r', 'cmd_vel_in:=/cmd_vel_nav_smoothed', '-r', 'cmd_vel_out:=/cmd_vel',
                                 '-p', f'allow_motion:={str(allow).lower()}', '-p', 'require_localization:=false'],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    # Case 1: default (allow_motion false)
    gate = start_gate(False)
    try:
        run(3.0)
        out.clear()
        run(2.0, v=0.05)
        check('blocked by default: every output zero', out and all(v == 0 and w == 0 for _, v, w in out),
              f'{len(out)} messages')
        r = authorize(True)
        check('authorization refused when allow_motion false', not r.success, r.message)
        check('status reports not permitted', status.get('motion_permitted') is False, status.get('reason', ''))
    finally:
        gate.terminate()
        gate.wait(10)

    # Case 2: allow_motion true
    out.clear()
    status.clear()
    gate = start_gate(True)
    try:
        run(3.0)
        r = authorize(True)
        check('authorization accepted with fresh inputs', r.success, r.message)
        out.clear()
        run(2.0, v=0.5, w=-2.0)
        forwarded = [o for o in out if o[1] != 0 or o[2] != 0]
        check('commands forwarded and clamped to 0.10 m/s, 0.40 rad/s', forwarded and
              all(abs(v - 0.10) < 1e-9 and abs(w + 0.40) < 1e-9 for _, v, w in forwarded),
              f'{len(forwarded)} forwarded')
        run(0.2, v=-0.05)  # let in-flight forward commands from the previous step arrive
        out.clear()
        run(1.0, v=-0.05)
        check('reverse blocked (no negative linear velocity published)',
              out and all(v >= 0 for _, v, _w in out) and all(v == 0 for _, v, _w in out[2:]),
              f'{len(out)} messages, min linear {min(v for _, v, _w in out) if out else None}')
        out.clear()
        t0 = time.monotonic()
        run(2.5, v=0.05, heartbeat=False)
        stops = [t for t, v, w in out if v == 0 and w == 0]
        moving_late = [t for t, v, w in out if v != 0 and t - t0 > 1.5]
        check('heartbeat loss -> zero within 1.5 s and fault latched',
              stops and stops[0] - t0 <= 1.5 and not moving_late and 'heartbeat' in str(status.get('fault')),
              f'first zero after {stops[0] - t0:.2f} s; fault={status.get("fault")}' if stops else 'no zero seen')
        out.clear()
        run(1.0, v=0.05)
        check('stays stopped after inputs return (re-authorization required)',
              out and all(v == 0 for _, v, _w in out), status.get('reason', ''))
        r = authorize(True)
        run(1.0, v=0.05)
        out.clear()
        t0 = time.monotonic()
        run(1.5, v=0.05, sensors=False)
        moving_late = [t for t, v, w in out if v != 0 and t - t0 > 1.0]
        check('LiDAR/odometry loss -> zero, fault latched', not moving_late and 'scan' in str(status.get('fault')),
              str(status.get('fault')))
    finally:
        gate.terminate()
        gate.wait(10)
    node.destroy_node()
    rclpy.shutdown()
    failed = [r for r in results if not r['ok']]
    print(json.dumps(dict(results=results, overall='PASS' if not failed else 'FAIL',
                          note='Synthetic inputs on an isolated ROS domain; not a hardware test.'), indent=1))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
