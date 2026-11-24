#!/usr/bin/env python3
"""Headless unexpected-obstacle trial on the validated saved map (Gazebo + AMCL + Nav2).

Owns every process it starts. One trial = fresh simulation at Home -> localization gate ->
pre-leg to a start destination -> scenario setup -> named-destination test leg sent through
the mission-control adapter -> localization gate -> clean shutdown.

Scenarios (obstacles are Gazebo boxes that are NOT in the saved map; the map is never edited):
  baseline   no obstacle
  static     obstacle present before the test leg starts
  dynamic    obstacle spawned during the test leg once the robot crosses a trigger line
  blocked    obstacle panel closing the only doorway to the destination
  removal    obstacle spawned, observed in the costmap, deleted, clearing verified, then
             the test leg runs through the freed space

Records (simulation only): adapter events and Nav2 feedback, every /plan, simulator-truth
trajectory (/odom; WORLD odometry at the world origin), /amcl_pose, global/local costmap
obstacle-cell counts and snapshots, LiDAR returns on the obstacle, footprint clearance to the
obstacle and to the world walls/furniture, and the /map message hash before and after.
"""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'deployment/src/team13_mission_control'))
from demo_workflow import running_stack_processes, stop_process  # noqa: E402
from generate_construction_drawing import parse_world  # noqa: E402

MAP = ROOT / 'deployment/src/team13_robot_bringup/maps/office_explored_20261123.yaml'
# Simulation collision outline of the robot in base_link (from gazebo_robot.launch.py boxes).
ROBOT_BOX = [(-0.0806, -0.080), (0.0845, -0.080), (0.0845, 0.080), (-0.0806, 0.080)]
LETHAL = 99  # OccupancyGrid costmap value for inscribed/lethal (253/254 scaled)

SCENARIOS = {
    'baseline': dict(obstacles=[]),
    'static': dict(obstacles=[('obstacle_b', -0.35, 0.30, 0.30, 0.30)], when='before'),
    'dynamic': dict(obstacles=[('obstacle_c', -0.35, 0.30, 0.30, 0.30)], when='trigger',
                    trigger_x=0.45),
    'blocked': dict(obstacles=[('doorway_block', -1.0, 0.65, 1.0, 0.10)], when='before'),
    'removal': dict(obstacles=[('obstacle_e', -0.35, 0.30, 0.30, 0.30)], when='remove_before_leg'),
}


def box_sdf(name, sx, sy, sz=0.5):
    return f'''<?xml version="1.0"?><sdf version="1.6"><model name="{name}"><static>true</static>
<link name="body"><collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
</collision><visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>0.85 0.55 0.2 1</ambient><diffuse>0.85 0.55 0.2 1</diffuse></material>
</visual></link></model></sdf>'''


def rect(cx, cy, sx, sy):
    return [(cx - sx / 2, cy - sy / 2), (cx + sx / 2, cy - sy / 2), (cx + sx / 2, cy + sy / 2),
            (cx - sx / 2, cy + sy / 2)]


def transform(points, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def _seg_point(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _overlap(p, q):
    for poly in (p, q):
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            nx, ny = b[1] - a[1], a[0] - b[0]
            pa = [nx * x + ny * y for x, y in p]
            qa = [nx * x + ny * y for x, y in q]
            if max(pa) < min(qa) or max(qa) < min(pa):
                return False
    return True


def polygon_distance(p, q):
    """Minimum distance between two convex polygons; 0 when they touch or overlap."""
    if _overlap(p, q):
        return 0.0
    edges = lambda poly: [(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))]
    return min([_seg_point(v, a, b) for v in p for a, b in edges(q)]
               + [_seg_point(v, a, b) for v in q for a, b in edges(p)])


def rect_point_distance(polygon, px, py):
    xs, ys = [v[0] for v in polygon], [v[1] for v in polygon]
    return math.hypot(max(min(xs) - px, 0.0, px - max(xs)), max(min(ys) - py, 0.0, py - max(ys)))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder:
    """Separate rclpy context in a background thread; writes JSON lines as data arrives."""

    def __init__(self, out, obstacles):
        self.out, self.obstacles = out, obstacles  # obstacles: name -> rect polygon (world)
        self.active_obstacles = set()
        self.streams = {k: (out / f'{k}.jsonl').open('x') for k in
                        ('plans', 'truth', 'amcl', 'costmap_counts', 'scan_hits', 'markers')}
        self.lock = threading.Lock()
        self.truth = None
        self.min_clearance = defaultdict(lambda: math.inf)
        self.min_wall_clearance = math.inf
        self.first = {}
        self.snapshots = {}
        self.map_hashes = []
        self.world_boxes = [rect(e['cx'], e['cy'], e['sx'], e['sy']) for e in parse_world(ROOT / 'worlds/office.world')]
        self.baseline = {}
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        if not self.ready.wait(30):
            raise RuntimeError('recorder did not start')

    def write(self, stream, data):
        with self.lock:
            self.streams[stream].write(json.dumps(data) + '\n')
            self.streams[stream].flush()

    def mark(self, label, **data):
        record = dict(label=label, sim_s=self.now(), wall=time.time(), **data)
        self.write('markers', record)
        print(f'[trial] {label} {data}', flush=True)
        return record

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _run(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from gazebo_msgs.srv import DeleteEntity, SpawnEntity
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
        from sensor_msgs.msg import LaserScan
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        node = self.node = rclpy.create_node('obstacle_trial_recorder', context=self.context,
                                             parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.spawn_client = node.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = node.create_client(DeleteEntity, '/delete_entity')
        self._spawn_type, self._delete_type = SpawnEntity, DeleteEntity
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(NavPath, '/plan', self._plan, 10)
        node.create_subscription(Odometry, '/odom', self._odom, 50)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl, latched)
        node.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: self._costmap('global', m), 2)
        node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: self._costmap('local', m), 2)
        node.create_subscription(OccupancyGrid, '/map', self._map, latched)
        node.create_subscription(LaserScan, '/scan', self._scan, 5)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        self.ready.set()
        while not self.stop.is_set():
            executor.spin_once(timeout_sec=0.05)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=self.context)

    # --------------------------------------------------------------- callbacks
    def _plan(self, msg):
        pts = [(round(p.pose.position.x, 3), round(p.pose.position.y, 3)) for p in msg.poses]
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        self.write('plans', dict(sim_s=self.now(), frame=msg.header.frame_id, length_m=round(length, 3),
                                 active_obstacles=sorted(self.active_obstacles), points=pts))

    def _odom(self, msg):
        p = msg.pose.pose.position
        pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        self.truth = pose
        footprint = transform(ROBOT_BOX, *pose)
        for name in self.active_obstacles:
            d = polygon_distance(footprint, self.obstacles[name])
            self.min_clearance[name] = min(self.min_clearance[name], d)
        wall = min(polygon_distance(footprint, box) for box in self.world_boxes)
        self.min_wall_clearance = min(self.min_wall_clearance, wall)
        t = self.now()
        if t - getattr(self, '_last_truth', -1) >= 0.1:
            self._last_truth = t
            self.write('truth', dict(sim_s=t, x=round(pose[0], 4), y=round(pose[1], 4), yaw=round(pose[2], 4),
                                     vx=round(msg.twist.twist.linear.x, 4), wz=round(msg.twist.twist.angular.z, 4),
                                     wall_clearance_m=round(wall, 4),
                                     obstacle_clearance_m={n: round(polygon_distance(footprint, self.obstacles[n]), 4)
                                                           for n in self.active_obstacles}))

    def _amcl(self, msg):
        p = msg.pose.pose.position
        self.write('amcl', dict(sim_s=self.now(), x=p.x, y=p.y, yaw=yaw_of(msg.pose.pose.orientation)))

    def _cells(self, msg, polygon, pad):
        info = msg.info
        xs = [v[0] for v in polygon]
        ys = [v[1] for v in polygon]
        ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution
        j0, j1 = math.floor((min(xs) - pad - ox) / res), math.floor((max(xs) + pad - ox) / res)
        i0, i1 = math.floor((min(ys) - pad - oy) / res), math.floor((max(ys) + pad - oy) / res)
        count = 0
        for i in range(max(i0, 0), min(i1, info.height - 1) + 1):
            row = msg.data[i * info.width:(i + 1) * info.width]
            count += sum(1 for j in range(max(j0, 0), min(j1, info.width - 1) + 1) if row[j] >= LETHAL)
        return count

    def _costmap(self, which, msg):
        # Local costmap frame is odom; in this simulation odom == world (WORLD odometry, spawn at origin).
        counts = {name: self._cells(msg, poly, 0.05) for name, poly in self.obstacles.items()}
        t = self.now()
        self.write('costmap_counts', dict(sim_s=t, costmap=which, frame=msg.header.frame_id,
                                          active=sorted(self.active_obstacles), lethal_cells=counts))
        for name, n in counts.items():
            key = f'{which}_marked_{name}'
            base = self.baseline.get((which, name))
            if base is not None and n > base and name in self.active_obstacles and key not in self.first:
                self.first[key] = t
                self._snapshot(f'{which}_at_detection_{name}', msg)
        self._latest = getattr(self, '_latest', {})
        self._latest[which] = msg

    def _snapshot(self, label, msg):
        import numpy as np
        info = msg.info
        grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        np.savez_compressed(self.out / f'costmap_{label}.npz', data=grid, resolution=info.resolution,
                            origin=(info.origin.position.x, info.origin.position.y), frame=msg.header.frame_id,
                            sim_s=self.now())
        self.snapshots[label] = self.now()

    def snapshot_latest(self, label):
        for which, msg in getattr(self, '_latest', {}).items():
            self._snapshot(f'{which}_{label}', msg)

    def _map(self, msg):
        self.map_hashes.append(dict(sim_s=self.now(), sha256=hashlib.sha256(bytes(
            (v + 256) % 256 for v in msg.data)).hexdigest(), width=msg.info.width, height=msg.info.height,
            occupied=sum(1 for v in msg.data if v == 100), free=sum(1 for v in msg.data if v == 0),
            unknown=sum(1 for v in msg.data if v == -1)))

    def _scan(self, msg):
        if self.truth is None or not self.active_obstacles:
            return
        x, y, yaw = self.truth  # radar_Link is directly above base_link in the model
        hits = defaultdict(int)
        for k, r in enumerate(msg.ranges):
            if not (msg.range_min < r < msg.range_max):
                continue
            a = yaw + msg.angle_min + k * msg.angle_increment
            px, py = x + r * math.cos(a), y + r * math.sin(a)
            for name in self.active_obstacles:
                if rect_point_distance(self.obstacles[name], px, py) <= 0.03:
                    hits[name] += 1
        t = self.now()
        for name, n in hits.items():
            if f'scan_{name}' not in self.first:
                self.first[f'scan_{name}'] = t
        if hits:
            self.write('scan_hits', dict(sim_s=t, hits=dict(hits)))

    # --------------------------------------------------------------- gazebo
    def _call(self, client, request, timeout=20):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {client.srv_name} unavailable')
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                raise RuntimeError(f'{client.srv_name} timed out')
            time.sleep(0.05)
        return future.result()

    def spawn(self, name, cx, cy, sx, sy):
        for which in ('global', 'local'):  # lethal cells already there (e.g. partition inflation)
            self.baseline[(which, name)] = self.lethal_count(which, name) or 0
        request = self._spawn_type.Request()
        request.name, request.xml = name, box_sdf(name, sx, sy)
        request.initial_pose.position.x, request.initial_pose.position.y = cx, cy
        request.initial_pose.position.z = 0.25
        result = self._call(self.spawn_client, request)
        if not result.success:
            raise RuntimeError(f'spawn {name} failed: {result.status_message}')
        self.active_obstacles.add(name)
        return self.mark('obstacle_spawned', name=name, center=[cx, cy], size=[sx, sy],
                         baseline_lethal_cells={w: self.baseline[(w, name)] for w in ('global', 'local')},
                         robot_truth=self.truth,
                         robot_to_obstacle_m=round(polygon_distance(transform(ROBOT_BOX, *self.truth),
                                                                    self.obstacles[name]), 3)
                         if self.truth else None)

    def delete(self, name):
        request = self._delete_type.Request()
        request.name = name
        result = self._call(self.delete_client, request)
        if not result.success:
            raise RuntimeError(f'delete {name} failed: {result.status_message}')
        self.active_obstacles.discard(name)
        return self.mark('obstacle_deleted', name=name)

    def lethal_count(self, which, name):
        msg = getattr(self, '_latest', {}).get(which)
        return None if msg is None else self._cells(msg, self.obstacles[name], 0.05)

    def close(self):
        self.stop.set()
        self.thread.join(10)
        for s in self.streams.values():
            s.close()


def wait_for(predicate, timeout, period=0.2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(period)
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--output', type=Path, required=True, help='NEW trial directory')
    p.add_argument('--scenario', choices=sorted(SCENARIOS), required=True)
    p.add_argument('--start', default='Hallway', help='pre-leg destination (from Home)')
    p.add_argument('--destination', default='North Room')
    p.add_argument('--mission-timeout', type=float, default=420.0, help='adapter mission limit (wall s)')
    p.add_argument('--startup-timeout', type=float, default=300.0)
    p.add_argument('--navigation-args', nargs='*', default=[])
    a = p.parse_args()
    if running_stack_processes():
        p.error(f'Stop existing simulation/navigation processes first: {running_stack_processes()}')
    out = a.output.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=False)
    scenario = SCENARIOS[a.scenario]
    obstacles = {n: rect(cx, cy, sx, sy) for n, cx, cy, sx, sy in scenario['obstacles']}
    summary = dict(scenario=a.scenario, start=a.start, destination=a.destination,
                   obstacles=[dict(name=n, center=[cx, cy], size=[sx, sy]) for n, cx, cy, sx, sy in scenario['obstacles']],
                   map=str(MAP), map_file_sha256_before=hashlib.sha256((MAP.parent / 'office_explored_20261123.pgm').read_bytes()).hexdigest(),
                   navigation_args=a.navigation_args, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                   result='RUNNING', limitation='Simulation only (Gazebo Classic, simulated LiDAR and drivetrain).')
    (out / 'arguments.json').write_text(json.dumps(vars(a), default=str, indent=2) + '\n')

    def save():
        (out / 'trial_summary.json').write_text(json.dumps(summary, indent=2, default=str) + '\n')

    log = (out / 'stack.log').open('x')
    command = ['ros2', 'launch', 'team13_simulation', 'navigation.launch.py', 'start_gazebo:=true', 'gui:=false',
               'rviz:=false', f'map:={MAP}', 'set_initial_pose:=true', *a.navigation_args]
    (out / 'stack.command.json').write_text(json.dumps(command) + '\n')
    import signal
    stack = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             start_new_session=True, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
    recorder = adapter = None
    cleanup = []
    try:
        if not wait_for(lambda: (out / 'stack.log').read_text(errors='replace').count('Managed nodes are active') >= 2
                        or stack.poll() is not None, a.startup_timeout, 2) or stack.poll() is not None:
            raise RuntimeError('navigation stack did not become active')

        def gate(label, attempt=1):
            # check_localization.py refuses to overwrite: one report file per attempt.
            report = out / f'localization_{label}_try{attempt}.json'
            code = subprocess.run([sys.executable, str(ROOT / 'scripts/check_localization.py'), '--map', str(MAP),
                                   '--output', str(report), '--max-xy-error', '0.15', '--max-yaw-error', '0.15'],
                                  capture_output=True, text=True, timeout=120)
            (out / f'localization_{label}_try{attempt}.log').write_text(code.stdout + code.stderr)
            data = json.loads(report.read_text()) if report.exists() else {}
            summary[f'localization_{label}'] = dict(
                attempt=attempt, exit_code=code.returncode, **data.get('localization_error_vs_simulator_truth', {}),
                scan_match=data.get('scan_alignment', {}).get('matched_fraction'),
                failed_checks=[k for k, v in data.get('checks', {}).items() if v is False])
            save()
            return code.returncode == 0

        for attempt in range(1, 4):
            if gate('initial', attempt):
                break
            time.sleep(5)
        else:
            raise RuntimeError('initial localization gate failed')
        recorder = Recorder(out, obstacles)
        wait_for(lambda: recorder.map_hashes and recorder.truth, 20)
        from team13_mission_control.ros_adapter import MissionAdapter
        adapter = MissionAdapter(event_log=out / 'mission_events.jsonl', mission_timeout_s=a.mission_timeout,
                                 feedback_timeout_s=15.0, accept_timeout_s=15.0, cancel_timeout_s=30.0)
        adapter.start()
        if not wait_for(lambda: adapter.status().get('connected'), 30):
            raise RuntimeError('adapter: /navigate_to_pose unavailable')

        def run_leg(label, name, during=None):
            recorder.mark(f'{label}_start', destination=name, robot_truth=recorder.truth)
            mission = adapter.go_to(name).result(timeout=20)
            t0 = time.monotonic()
            while True:
                s = adapter.status()
                if s.get('mission_id') == mission and s['state'] not in ('IDLE', 'SENDING', 'ACTIVE', 'CANCELING'):
                    break
                if during:
                    during()
                if time.monotonic() - t0 > a.mission_timeout + 120:
                    raise RuntimeError(f'{label}: adapter did not reach a terminal state')
                time.sleep(0.1)
            history = s['history'][-1] if s['history'] else {}
            leg = dict(destination=name, state=s['state'], detail=s['detail'], duration_wall_s=history.get('duration_s'),
                       recoveries=history.get('recoveries'), final_truth=recorder.truth)
            recorder.mark(f'{label}_end', **leg)
            return leg

        summary['pre_leg'] = run_leg('pre_leg', a.start)
        save()
        if summary['pre_leg']['state'] != 'SUCCEEDED':
            raise RuntimeError('pre-leg did not succeed; scenario not run')
        when = scenario.get('when')
        if when in ('before', 'remove_before_leg'):
            for n, cx, cy, sx, sy in scenario['obstacles']:
                recorder.spawn(n, cx, cy, sx, sy)
            for n in obstacles:
                marked = wait_for(lambda: (recorder.lethal_count('global', n) or 0) > recorder.baseline[('global', n)], 30)
                summary.setdefault('pre_leg_detection', {})[n] = dict(
                    global_marked=bool(marked), lethal_cells=recorder.lethal_count('global', n))
            recorder.snapshot_latest('before_leg')
        if when == 'remove_before_leg':
            for n in obstacles:
                recorder.delete(n)
                t0 = time.monotonic()
                cleared = wait_for(lambda: recorder.lethal_count('global', n) <= recorder.baseline[('global', n)], 60)
                summary.setdefault('removal', {})[n] = dict(
                    global_cleared=bool(cleared), wall_s_to_clear=round(time.monotonic() - t0, 1),
                    baseline_lethal_cells=recorder.baseline[('global', n)],
                    lethal_cells_after=recorder.lethal_count('global', n),
                    local_lethal_cells_after=recorder.lethal_count('local', n))
            recorder.snapshot_latest('after_removal')
        save()
        trigger = {}

        def during():
            if when == 'trigger' and not trigger and recorder.truth and recorder.truth[0] < scenario['trigger_x']:
                trigger['spawned'] = True
                recorder.snapshot_latest('before_dynamic_obstacle')
                for n, cx, cy, sx, sy in scenario['obstacles']:
                    trigger[n] = recorder.spawn(n, cx, cy, sx, sy)
        leg = run_leg('test_leg', a.destination, during)
        recorder.snapshot_latest('end_of_test_leg')
        goal = adapter.destinations.lookup(a.destination)
        if leg['final_truth']:
            fx, fy, fyaw = leg['final_truth']
            leg['final_xy_error_truth_m'] = round(math.hypot(fx - goal.x, fy - goal.y), 3)
            leg['final_yaw_error_truth_rad'] = round(abs(math.atan2(math.sin(fyaw - goal.yaw), math.cos(fyaw - goal.yaw))), 3)
        summary['test_leg'] = leg
        summary['dynamic_trigger'] = trigger or None
        summary['first_detection_sim_s'] = dict(recorder.first)
        summary['min_obstacle_clearance_m'] = {k: round(v, 4) for k, v in recorder.min_clearance.items()}
        summary['min_wall_or_furniture_clearance_m'] = round(recorder.min_wall_clearance, 4)
        summary['contact_detected'] = (any(v <= 0.0 for v in recorder.min_clearance.values())
                                       or recorder.min_wall_clearance <= 0.0)
        gate('after_test_leg')
        hashes = recorder.map_hashes
        summary['map_topic'] = dict(first=hashes[0] if hashes else None, last=hashes[-1] if hashes else None,
                                    messages=len(hashes),
                                    unchanged=bool(hashes) and len({h['sha256'] for h in hashes}) == 1)
        summary['map_file_sha256_after'] = hashlib.sha256((MAP.parent / 'office_explored_20261123.pgm').read_bytes()).hexdigest()
        summary['map_file_unchanged'] = summary['map_file_sha256_after'] == summary['map_file_sha256_before']
        summary['nav2_bond_failures'] = (out / 'stack.log').read_text(errors='replace').count('CRITICAL FAILURE')
        summary['result'] = 'COMPLETED'
    except BaseException as error:
        summary['result'] = 'ERROR'
        summary['error'] = f'{type(error).__name__}: {error}'
        raise
    finally:
        if adapter:
            adapter.shutdown(cancel_active=True)
        if recorder:
            for n in list(recorder.active_obstacles):
                try:
                    recorder.delete(n)
                except Exception as error:  # the simulation is stopped next anyway
                    cleanup.append(f'delete {n}: {error}')
            recorder.close()
        stop_process(stack, 'stack', cleanup)
        summary['cleanup'] = cleanup
        summary['leftover_processes'] = running_stack_processes()
        summary['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        save()
        log.close()
        print(json.dumps({k: summary.get(k) for k in ('scenario', 'result', 'test_leg', 'min_obstacle_clearance_m',
                                                      'contact_detected', 'map_file_unchanged')}, default=str, indent=1))


if __name__ == '__main__':
    main()
