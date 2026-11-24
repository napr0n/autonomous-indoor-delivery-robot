#!/usr/bin/env python3
"""Humble NAV-003 recorder. Default is planning ONLY; --execute enables motion.
Run from source; does not require a package rebuild or parameter changes.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

FIELDS = ['trial', 'mode', 'goal_x_m', 'goal_y_m', 'goal_yaw_rad',
          'initial_x_m', 'initial_y_m', 'initial_yaw_rad', 'plan_status',
          'planning_time_s', 'planned_length_m', 'plan_endpoint_error_m',
          'navigation_status', 'start_sim_s', 'end_sim_s', 'elapsed_sim_s',
          'elapsed_wall_s', 'final_x_m', 'final_y_m', 'final_yaw_rad',
          'final_tf_stamp_sim_s', 'xy_error_m', 'yaw_error_rad',
          'recovery_count_max_observed', 'feedback_messages', 'notes']


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def seconds(t):
    return t.sec + t.nanosec*1e-9


class Recorder(Node):
    def __init__(self, directory):
        super().__init__('nav003_recorder', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.stream = (directory / 'events.jsonl').open('x')
        self.recoveries = None
        self.feedback_count = 0

    def event(self, kind, data):
        self.stream.write(json.dumps({'kind': kind, 'sim_s': self.now(),
                                      'data': data})+'\n')
        self.stream.flush()

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def pose(self):
        # Query a common past time: AMCL intentionally future-dates map->odom.
        # Latest TF can race /clock delivery; interpolation avoids that race.
        from rclpy.duration import Duration
        t = self.buffer.lookup_transform('map', 'base_link',
            self.get_clock().now()-Duration(seconds=.1))
        stamp = seconds(t.header.stamp)
        if not -0.05 <= self.now()-stamp <= 0.5:
            raise RuntimeError('map/base_link TF is stale or future-dated')
        p, q = t.transform.translation, t.transform.rotation
        return dict(x=p.x, y=p.y, yaw=yaw(q), stamp_sim_s=stamp)

    def wait_pose(self, wall_limit=5, not_before=None):
        deadline = time.monotonic()+wall_limit
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.05)
            try:
                pose = self.pose()
                if not_before is not None and pose['stamp_sim_s'] < not_before:
                    raise RuntimeError('Waiting for a TF sample at or after the action result')
                return pose
            except Exception as error:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'Pose unavailable after bounded TF retry: {error}')
        raise RuntimeError('ROS shutdown while waiting for pose')

    def feedback(self, msg):
        self.feedback_count += 1
        n = msg.feedback.number_of_recoveries
        self.recoveries = n if self.recoveries is None else max(n, self.recoveries)
        self.event('navigation_feedback', message_to_ordereddict(msg.feedback))

    def wait(self, future, wall_limit=30, sim_limit=None):
        wall, sim = time.monotonic(), self.now()
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic()-wall > wall_limit:
                raise TimeoutError('wall watchdog expired (not a simulation duration)')
            if sim_limit is not None and self.now()-sim > sim_limit:
                raise TimeoutError('simulation watchdog expired')
            if self.now() < sim:
                raise RuntimeError('simulation clock reset during trial')
        if not future.done():
            raise RuntimeError('ROS shutdown before result')
        return future.result()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True, help='NEW per-trial directory')
    p.add_argument('--trial', required=True)
    p.add_argument('--x', type=float, default=1.75)
    p.add_argument('--y', type=float, default=0.0)
    p.add_argument('--yaw', type=float, default=math.pi/2, help='radians')
    p.add_argument('--planner-action', default='/compute_path_to_pose')
    p.add_argument('--nav-action', default='/navigate_to_pose')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--notes', default='')
    a = p.parse_args()
    if not all(math.isfinite(v) for v in (a.x,a.y,a.yaw)):
        p.error('goal must be finite')
    a.out.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    n = Recorder(a.out)
    row = dict.fromkeys(FIELDS, '')
    row.update(trial=a.trial, mode='navigation' if a.execute else 'planning_only',
               goal_x_m=a.x, goal_y_m=a.y, goal_yaw_rad=a.yaw, notes=a.notes)
    handle = None
    try:
        # Require advancing clock and a fresh TF; no synthetic start is injected.
        deadline, previous = time.monotonic()+15, n.now()
        while True:
            rclpy.spin_once(n, timeout_sec=.1)
            try:
                initial = n.pose()
                if n.now() > previous and previous > 0:
                    break
            except Exception:
                pass
            previous = n.now()
            if time.monotonic() > deadline:
                raise RuntimeError('No advancing /clock and fresh map/base_link TF')
        n.event('initial_pose', initial)
        for k in ('x','y','yaw'):
            row[f'initial_{k}_'+('rad' if k=='yaw' else 'm')] = initial[k]
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = n.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = a.x, a.y
        goal.pose.orientation.z = math.sin(a.yaw/2)
        goal.pose.orientation.w = math.cos(a.yaw/2)
        planner = ActionClient(n, ComputePathToPose, a.planner_action)
        if not planner.wait_for_server(timeout_sec=10):
            raise RuntimeError('Planning action unavailable; verify ros2 action list -t')
        request = ComputePathToPose.Goal()
        request.goal, request.planner_id, request.use_start = goal, 'GridBased', False
        n.event('planning_request', message_to_ordereddict(request))
        handle = n.wait(planner.send_goal_async(request))
        if not handle.accepted:
            row['plan_status'] = 'REJECTED'
            raise RuntimeError('Planning goal rejected')
        result = n.wait(handle.get_result_async())
        handle = None
        row['plan_status'] = result.status
        n.event('planning_result', message_to_ordereddict(result))
        points = result.result.path.poses
        row['planning_time_s'] = seconds(result.result.planning_time)
        if result.status != 4 or len(points) < 2:
            raise RuntimeError('Planner did not return SUCCEEDED with >=2 poses')
        if result.result.path.header.frame_id != 'map':
            raise RuntimeError('Path frame is not map')
        row['planned_length_m'] = sum(math.hypot(b.pose.position.x-c.pose.position.x,
            b.pose.position.y-c.pose.position.y) for c,b in zip(points,points[1:]))
        end = points[-1].pose.position
        row['plan_endpoint_error_m'] = math.hypot(end.x-a.x,end.y-a.y)
        with (a.out/'path.csv').open('x') as f:
            w = csv.writer(f)
            w.writerow(['x_m','y_m','yaw_rad'])
            w.writerows((v.pose.position.x,v.pose.position.y,yaw(v.pose.orientation)) for v in points)
        if row['plan_endpoint_error_m'] > .1:
            raise RuntimeError('Planner endpoint differs by >0.10 m; inspect before motion')
        if not a.execute:
            return
        before = n.wait_pose()
        if math.hypot(before['x']-initial['x'],before['y']-initial['y']) > .05:
            raise RuntimeError('Robot moved during planning; repeat trial')
        nav = ActionClient(n, NavigateToPose, a.nav_action)
        if not nav.wait_for_server(timeout_sec=10):
            raise RuntimeError('Navigation action unavailable')
        request = NavigateToPose.Goal()
        goal.header.stamp = n.get_clock().now().to_msg()
        request.pose = goal
        n.event('navigation_request', message_to_ordereddict(request))
        row['start_sim_s'], wall = n.now(), time.monotonic()
        handle = n.wait(nav.send_goal_async(request, feedback_callback=n.feedback))
        if not handle.accepted:
            handle = None
            row['navigation_status'] = 'REJECTED'
            raise RuntimeError('Navigation goal rejected')
        result = n.wait(handle.get_result_async(), wall_limit=900, sim_limit=300)
        handle = None
        row.update(navigation_status=result.status, end_sim_s=n.now(),
                   elapsed_wall_s=time.monotonic()-wall)
        row['elapsed_sim_s'] = row['end_sim_s']-row['start_sim_s']
        n.event('navigation_result', message_to_ordereddict(result))
        try:
            final = n.wait_pose(not_before=row['end_sim_s'])
        except RuntimeError as error:
            row['notes'] += f' | FINAL_POSE_UNAVAILABLE: {error}'
            n.event('final_pose_unavailable', str(error))
            return  # Preserve terminal action result; leave error metrics empty.
        n.event('final_pose_after_result', final)
        row.update(final_x_m=final['x'], final_y_m=final['y'], final_yaw_rad=final['yaw'],
                   final_tf_stamp_sim_s=final['stamp_sim_s'],
                   xy_error_m=math.hypot(final['x']-a.x,final['y']-a.y),
                   yaw_error_rad=abs(math.atan2(math.sin(final['yaw']-a.yaw),
                                               math.cos(final['yaw']-a.yaw))))
    except (Exception, KeyboardInterrupt) as e:
        row['notes'] += f' | INCOMPLETE/ERROR: {type(e).__name__}: {e}'
        print(row['notes'])
        if handle is not None and handle.accepted:
            try:
                response = n.wait(handle.cancel_goal_async(), wall_limit=10)
                n.event('cancel_response', message_to_ordereddict(response))
                print('Cancellation requested; confirm robot stopped in RViz.')
            except Exception as cancel_error:
                print(f'CANCEL FAILED: {cancel_error}; use RViz Cancel immediately.')
        raise
    finally:
        row.update(recovery_count_max_observed=n.recoveries if n.recoveries is not None else '',
                   feedback_messages=n.feedback_count)
        with (a.out/'summary.csv').open('x') as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerow(row)
        print(json.dumps(row, indent=2))
        n.stream.close()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
