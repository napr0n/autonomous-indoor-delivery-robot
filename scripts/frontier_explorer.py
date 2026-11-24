#!/usr/bin/env python3
"""Single-robot frontier exploration through Nav2 only. No velocity publisher.
Assisted implementation; frontier method is generic, not copied from explore_lite.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseArray
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from frontier_geometry import candidates, map_counts, point_is_clear, path_is_clear


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Explorer(Node):
    def __init__(self, args):
        super().__init__('office_explorer', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args = args
        self.directory = args.output.expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=False)
        self.log = (self.directory/'events.jsonl').open('x')
        self.maps_file = (self.directory/'map_statistics.csv').open('x')
        self.maps = csv.DictWriter(self.maps_file, fieldnames=[
            'sim_s','map_stamp_sim_s','width','height','resolution_m','origin_x_m','origin_y_m',
            'free','occupied','unknown','intermediate','observed_area_m2'])
        self.maps.writeheader()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.goal_pub = self.create_publisher(PoseStamped, '/exploration/goal', 10)
        self.candidates_pub = self.create_publisher(PoseArray, '/exploration/candidates', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.stop_service = self.create_service(Trigger, '/exploration/stop', self.on_stop)
        self.grid = None
        self.map_received = None
        self.start_sim = None
        self.last_sim = 0.
        self.state = 'WAITING'
        self.nav_goal_handle = None
        self.cancel_requested = False
        self.target = None
        self.blacklist = []
        self.failures = []
        self.pending_acceptance = False
        self.shutdown_unconfirmed = False
        self.selected = self.plans_ok = self.plans_failed = 0
        self.nav_sent = self.success = self.failed = self.canceled = self.rejected = 0
        self.stop_sim = self.stop_wall = self.stop_reason = None
        self.recoveries = None
        self.deadline = None
        self.empty_since = None
        self.initial_area = None
        self.latest_counts = {}
        self.started_wall = time.monotonic()
        self.create_timer(1.0, self.tick)
        self.event('started', arguments=vars(args) | {'output':str(self.directory)})

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def event(self, kind, **data):
        self.log.write(json.dumps(dict(sim_s=self.now(), event=kind, **data))+'\n')
        self.log.flush()
        if kind != 'feedback':
            self.get_logger().info(f'{kind}: {data}')
        self.summary()

    def summary(self):
        if not hasattr(self, 'selected'):
            return
        end_sim = self.stop_sim if self.stop_sim is not None else self.now()
        elapsed = (end_sim-self.start_sim if self.start_sim is not None and end_sim >= self.start_sim else None)
        summary = dict(state=self.state, selected_candidates=self.selected,
                       plans_succeeded=self.plans_ok, plans_failed=self.plans_failed,
                       navigation_goals_sent=self.nav_sent, navigation_succeeded=self.success,
                       navigation_failed=self.failed, navigation_canceled=self.canceled,
                       navigation_rejected=self.rejected, stop_reason=self.stop_reason,
                       selection_stop_sim_s=self.stop_sim,
                       start_sim_s=self.start_sim, latest_sim_s=self.now(),
                       elapsed_sim_s=elapsed,
                       elapsed_wall_s=(self.stop_wall if self.stop_wall is not None else time.monotonic())-self.started_wall,
                       initial_observed_area_m2=self.initial_area, latest_map=self.latest_counts,
                       limitation='Cell statistics are not surveyed office coverage; no independent ground truth.')
        (self.directory/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')

    def on_map(self, msg):
        if msg.header.frame_id != 'map' or msg.info.width*msg.info.height != len(msg.data):
            self.stop('invalid_map_frame_or_dimensions')
            return
        if len(msg.data) > 250000 or msg.info.resolution <= 0:
            self.stop('map_size_or_resolution_limit')
            return
        self.grid = msg
        self.map_received = self.now()
        stats = map_counts(msg.data,msg.info.resolution)
        self.latest_counts = stats
        if self.initial_area is None and self.now() > 0:
            self.initial_area = stats['observed_area_m2']
        self.maps.writerow(dict(sim_s=self.now(), map_stamp_sim_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                               width=msg.info.width,height=msg.info.height,resolution_m=msg.info.resolution,
                               origin_x_m=msg.info.origin.position.x,origin_y_m=msg.info.origin.position.y,**stats))
        self.maps_file.flush()
        self.summary()

    def pose(self):
        t = self.buffer.lookup_transform('map','base_link',Time())
        age = self.now()-(t.header.stamp.sec+t.header.stamp.nanosec*1e-9)
        if not -.5 <= age <= 1.0:
            raise RuntimeError(f'stale/future TF age={age}')
        return (t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation))

    def on_stop(self, request, response):
        self.stop('operator_stop')
        response.success = True
        response.message = 'Selection disabled; cancellation requested. Check terminal result and stopped motion.'
        return response

    def stop(self, reason):
        if self.state == 'STOPPED':
            return
        self.state = 'STOPPED'
        self.stop_sim, self.stop_wall, self.stop_reason = self.now(),time.monotonic(),reason
        self.deadline = None
        self.event('stopped', reason=reason)
        self.cancel_active()

    def cancel_active(self):
        if self.nav_goal_handle is not None and not self.cancel_requested:
            self.cancel_requested = True
            f = self.nav_goal_handle.cancel_goal_async()
            f.add_done_callback(self.cancel_response)

    def cancel_response(self, future):
        try:
            self.event('cancel_response', goals_canceling=len(future.result().goals_canceling))
        except Exception as e:
            self.event('cancel_error', error=str(e))

    def tick(self):
        try:
            self.step()
        except Exception as e:
            self.stop(f'exception: {type(e).__name__}: {e}')

    def step(self):
        now = self.now()
        if self.state == 'STOPPED':
            return
        if now < self.last_sim:
            self.stop('clock_reset')
            return
        self.last_sim = now
        if self.start_sim is not None and now-self.start_sim >= self.args.max_sim_seconds:
            self.stop('simulation_duration_limit')
            return
        if self.state == 'CANCELING':
            if time.monotonic()-self.cancel_wall > 10:
                self.stop('action_timeout_cancellation_unconfirmed')
            return
        if self.deadline is not None and now > self.deadline:
            self.state = 'CANCELING'
            self.cancel_wall = time.monotonic()
            self.deadline = None
            self.event('action_timeout_cancel_requested')
            self.cancel_active()
            return
        if self.state not in ('WAITING','IDLE'):
            return
        if self.grid is None or now <= 0 or now-self.map_received > 10:
            return
        if not self.planner.server_is_ready() or not self.navigator.server_is_ready():
            return
        try:
            robot = self.pose()
        except Exception:
            return
        if self.start_sim is None:
            self.start_sim = now
            self.event('ready', initial_pose=robot)
        if self.nav_sent >= self.args.max_goals or self.selected >= self.args.max_candidates:
            self.stop('goal_or_candidate_limit')
            return
        m = self.grid
        targets, reason = candidates(np.asarray(m.data).reshape(m.info.height,m.info.width),
            m.info.resolution,(m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)),
            robot,clearance=self.args.clearance,min_enclosed_unknown=self.args.min_enclosed_unknown)
        unfiltered_count = len(targets)
        targets = [c for c in targets if not any(
            math.hypot(c['x']-x,c['y']-y) < .35 and now < expiry for x,y,expiry in self.blacklist)]
        if unfiltered_count and not targets:
            reason = 'all_clear_connected_targets_temporarily_or_permanently_excluded'
        poses = PoseArray()
        poses.header.frame_id, poses.header.stamp = 'map', self.get_clock().now().to_msg()
        poses.poses = [self.make_pose(c).pose for c in targets]
        self.candidates_pub.publish(poses)
        if not targets:
            if self.empty_since is None:
                self.empty_since = now
                self.event('no_candidate', reason=reason, after_blacklist=True, robot=robot,
                           candidates_before_exclusion=unfiltered_count,
                           permanent_exclusions=sum(expiry == float('inf') for _,_,expiry in self.blacklist))
            if any(now < expiry < float('inf') for _,_,expiry in self.blacklist):
                return  # Wait for temporary exclusions instead of claiming exhaustion.
            if now-self.empty_since >= 30:
                self.stop(reason+'_no_reachable_targets_under_current_constraints_not_full_coverage')
            return
        self.empty_since = None
        self.target = targets[0]
        self.selected += 1
        self.recoveries = None
        self.goal_pub.publish(self.make_pose(self.target))
        self.event('candidate_selected', sequence=self.selected, robot=robot, target=self.target)
        request = ComputePathToPose.Goal()
        request.goal, request.planner_id, request.use_start = self.make_pose(self.target), 'GridBased', False
        self.state, self.deadline = 'PLAN_SENDING', now+20
        self.pending_acceptance = True
        self.planner.send_goal_async(request).add_done_callback(self.plan_accepted)

    def make_pose(self, target):
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = 'map',self.get_clock().now().to_msg()
        pose.pose.position.x,pose.pose.position.y = target['x'],target['y']
        pose.pose.orientation.z,pose.pose.orientation.w = math.sin(target['yaw']/2),math.cos(target['yaw']/2)
        return pose

    def accepted(self, future, phase, callback):
        try:
            handle = future.result()
            self.pending_acceptance = False
            if not handle.accepted:
                if self.state != 'STOPPED':
                    self.reject(phase+'_rejected', planning=phase=='plan')
                return
            self.nav_goal_handle, self.cancel_requested = handle, False
            handle.get_result_async().add_done_callback(callback)
            if self.state in ('STOPPED','CANCELING'):
                self.cancel_active()  # Handles stop during in-flight goal acceptance.
            else:
                self.state = phase.upper()
        except Exception as e:
            self.stop(f'{phase}_acceptance_error: {e}')

    def plan_accepted(self, future):
        self.accepted(future,'plan',self.plan_done)

    def nav_accepted(self, future):
        self.accepted(future,'nav',self.nav_done)

    def reject(self, reason, planning):
        if planning:
            self.plans_failed += 1
        else:
            self.rejected += 1
        self.exclude_failed_target()
        self.nav_goal_handle, self.deadline = None,None
        self.state = 'IDLE'
        self.event('target_failed', reason=reason,target=self.target)

    def plan_done(self, future):
        self.nav_goal_handle = None
        try:
            result = future.result()
            if self.state == 'STOPPED':
                self.event('planning_terminal_after_stop',status=result.status)
                return
            if self.state == 'CANCELING':
                self.reject('planning_timeout',planning=True)
                return
            path = result.result.path
            points = path.poses
            if result.status != 4 or len(points) < 2 or path.header.frame_id != 'map':
                self.reject('no_valid_plan',planning=True)
                return
            endpoint = points[-1].pose.position
            if math.hypot(endpoint.x-self.target['x'],endpoint.y-self.target['y']) > .10:
                self.reject('plan_endpoint_tolerance',planning=True)
                return
            length = sum(math.hypot(b.pose.position.x-a.pose.position.x,b.pose.position.y-a.pose.position.y)
                         for a,b in zip(points,points[1:]))
            robot = self.pose()  # Require fresh TF and current-map clearance before motion.
            m = self.grid
            if (self.now()-self.map_received > 10 or not point_is_clear(
                    np.asarray(m.data).reshape(m.info.height,m.info.width),m.info.resolution,
                    (m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)),
                    (self.target['x'],self.target['y']),self.args.clearance)):
                self.reject('map_changed_or_target_not_clear',planning=True)
                return
            if self.target.get('recovery') and not path_is_clear(
                    np.asarray(m.data).reshape(m.info.height,m.info.width),m.info.resolution,
                    (m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)),
                    [robot]+[(p.pose.position.x,p.pose.position.y) for p in points],self.args.clearance):
                self.reject('recovery_path_not_clear',planning=True)
                return
            self.plans_ok += 1
            self.event('plan_succeeded',length_m=length,
                       planning_time_s=result.result.planning_time.sec+result.result.planning_time.nanosec*1e-9,
                       points=[[p.pose.position.x,p.pose.position.y] for p in points])
            request = NavigateToPose.Goal()
            request.pose = self.make_pose(self.target)
            self.state,self.deadline = 'NAV_SENDING',self.now()+self.args.goal_timeout
            self.nav_sent += 1
            self.pending_acceptance = True
            self.navigator.send_goal_async(request,feedback_callback=self.feedback).add_done_callback(self.nav_accepted)
        except Exception as e:
            self.stop(f'planning_result_error: {e}')

    def exclude_failed_target(self):
        x,y = self.target['x'],self.target['y']
        self.failures.append((x,y))
        attempts = sum(math.hypot(x-a,y-b) < .35 for a,b in self.failures)
        self.blacklist.append((x,y,float('inf') if attempts >= 3 else self.now()+30))

    def exit_ready(self):
        if self.state != 'STOPPED':
            return False
        if not self.pending_acceptance and self.nav_goal_handle is None:
            return True
        if time.monotonic()-self.stop_wall > 10:
            self.shutdown_unconfirmed = True
            self.event('shutdown_cancellation_unconfirmed', action_may_still_be_active=True)
            return True
        return False

    def feedback(self, msg):
        f = msg.feedback
        self.recoveries = max(self.recoveries or 0,f.number_of_recoveries)
        # One sample per simulated second; preserve observed maximum between writes.
        sec = int(self.now())
        if sec != getattr(self,'feedback_second',None):
            self.feedback_second = sec
            self.event('feedback',recoveries_max_observed=self.recoveries,distance_remaining_m=f.distance_remaining,
                       x=f.current_pose.pose.position.x,y=f.current_pose.pose.position.y)

    def nav_done(self, future):
        self.nav_goal_handle = None
        try:
            result = future.result()
            if result.status == 4:
                self.success += 1
            elif result.status == 5:
                self.canceled += 1
            else:
                self.failed += 1
            # Successful viewpoints also cool down; failures stay excluded for this run.
            if result.status == 4:
                self.blacklist.append((self.target['x'],self.target['y'],self.now()+120))
            else:
                self.exclude_failed_target()
            self.deadline = None
            if self.state != 'STOPPED':
                self.state = 'IDLE'
            self.event('navigation_result',status=result.status,target=self.target,
                       recoveries_max_observed=self.recoveries)
        except Exception as e:
            self.stop(f'navigation_result_error: {e}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--validated-live-slam',action='store_true',
                        help='Operator has passed documented SLAM+Nav2 live gate')
    parser.add_argument('--output',required=True,type=Path,help='New evidence directory; must not exist')
    parser.add_argument('--max-wall-seconds',type=float,default=1800.)
    parser.add_argument('--max-sim-seconds',type=float,default=900.)
    parser.add_argument('--max-goals',type=int,default=20)
    parser.add_argument('--max-candidates',type=int,default=60)
    parser.add_argument('--goal-timeout',type=float,default=180.)
    parser.add_argument('--clearance',type=float,default=.19,help='Padded radius .14 + extra .05 m')
    parser.add_argument('--min-enclosed-unknown',type=float,default=1.0,
                        help='Ignore frontiers of enclosed unknown pockets smaller than this (m^2); 0 disables')
    args = parser.parse_args()
    if not args.validated_live_slam:
        parser.error('Pass live SLAM+Nav2 gate first, then supply --validated-live-slam')
    if (args.max_goals < 1 or args.max_candidates < 1 or args.max_sim_seconds <= 0 or
            args.goal_timeout <= 0 or args.max_wall_seconds <= 0 or args.clearance < .19 or
            args.min_enclosed_unknown < 0 or not math.isfinite(args.min_enclosed_unknown) or
            not all(math.isfinite(v) for v in (args.max_sim_seconds,args.max_wall_seconds,args.goal_timeout,args.clearance))):
        parser.error('Require positive limits and finite clearance >=0.19 m')
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Explorer(args)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            if node.exit_ready():
                break
            if time.monotonic()-node.started_wall > args.max_wall_seconds:
                node.stop('wall_duration_limit')
    except KeyboardInterrupt:
        # ROS signal handling may already have shut down context; service stop is preferred.
        node.stop('keyboard_interrupt')
        while rclpy.ok() and not node.exit_ready():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        if rclpy.ok():
            node.stop('process_shutdown')
        node.summary()
        node.log.close()
        node.maps_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.shutdown_unconfirmed:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
