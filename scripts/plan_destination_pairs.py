#!/usr/bin/env python3
"""Planning-only feasibility check: Nav2 ComputePathToPose between every pair of named destinations.

Requires a running saved-map stack (e.g. navigation.launch.py with the validated map). Sends no
navigation goal and commands no motion. Writes a JSON report.
    plan_destination_pairs.py --output report.json [--sim-time]
"""
import argparse
import itertools
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'deployment/src/team13_mission_control'))
from team13_mission_control import destinations as dm  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--sim-time', action='store_true')
    a = p.parse_args()
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    dset = dm.load()
    rclpy.init()
    node = rclpy.create_node('destination_pair_planner', parameter_overrides=[
        Parameter('use_sim_time', value=a.sim_time)])
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    if not client.wait_for_server(timeout_sec=30):
        sys.exit('/compute_path_to_pose unavailable')

    def pose(d):
        msg = PoseStamped()
        msg.header.frame_id = dset.frame_id
        msg.pose.position.x, msg.pose.position.y = d.x, d.y
        q = d.quaternion()
        msg.pose.orientation.z, msg.pose.orientation.w = q[2], q[3]
        return msg

    def wait(future, limit=30):
        end = time.monotonic() + limit
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        return future.result() if future.done() else None

    rows = []
    for start, goal in itertools.permutations(dset.destinations.values(), 2):
        request = ComputePathToPose.Goal()
        request.start, request.goal = pose(start), pose(goal)
        request.use_start, request.planner_id = True, 'GridBased'
        handle = wait(client.send_goal_async(request))
        result = wait(handle.get_result_async()) if handle and handle.accepted else None
        poses = result.result.path.poses if result else []
        length = sum(math.hypot(b.pose.position.x - c.pose.position.x, b.pose.position.y - c.pose.position.y)
                     for c, b in zip(poses, poses[1:]))
        ok = bool(result and result.status == 4 and len(poses) >= 2)
        rows.append(dict(start=start.name, goal=goal.name, planned=ok,
                         status=result.status if result else None, length_m=round(length, 3)))
        print(f'{"PASS" if ok else "FAIL"}  {start.name:>10s} -> {goal.name:<10s} {length:.2f} m', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    report = dict(pairs=rows, all_planned=all(r['planned'] for r in rows),
                  note='Nav2 NavFn planning on the global costmap only; no motion.')
    a.output.write_text(json.dumps(report, indent=2) + '\n')
    return 0 if report['all_planned'] else 1


if __name__ == '__main__':
    sys.exit(main())
