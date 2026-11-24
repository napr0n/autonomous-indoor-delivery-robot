#!/usr/bin/env python3
"""Unattended staged demonstration: explore -> save -> fresh AMCL stack -> goals.

Owns every process it starts. Run from this source checkout with the workspace
sourced and NO existing Gazebo/SLAM/Nav2 processes. Each stage is gated on
observable readiness (lifecycle logs, TF, localization checks), not on sleeps.
Completion demonstrates the staged workflow; it does not certify full coverage.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from frontier_geometry import point_is_clear  # noqa: E402

STACK_PROCESSES = ('gzserver', 'gzclient', 'async_slam_toolbox_node', 'amcl', 'map_server',
                   'controller_server', 'planner_server', 'bt_navigator', 'behavior_server',
                   'velocity_smoother', 'lifecycle_manager')


def running_stack_processes():
    """Exact executable names (pgrep -x avoids matching this script's own argv)."""
    found = []
    for name in STACK_PROCESSES:
        result = subprocess.run(['pgrep', '-x', name[:15]], capture_output=True, text=True)
        found += [f'{name}:{pid}' for pid in result.stdout.split()]
    return found


def stop_process(process, name, record):
    """SIGINT the launch parent only (it forwards to children), then escalate."""
    if process is None or process.poll() is not None:
        return
    steps = [(lambda: process.send_signal(signal.SIGINT), 60, 'SIGINT'),
             (lambda: os.killpg(process.pid, signal.SIGTERM), 20, 'SIGTERM group'),
             (lambda: os.killpg(process.pid, signal.SIGKILL), 10, 'SIGKILL group')]
    for send, timeout, label in steps:
        try:
            send()
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
            record.append(dict(process=name, signal=label, returncode=process.returncode))
            break
        except subprocess.TimeoutExpired:
            record.append(dict(process=name, signal=label, returncode='timeout'))
    # Children may outlive the launch parent briefly; reap the whole group.
    deadline = time.monotonic()+20
    while time.monotonic() < deadline:
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return
        time.sleep(.5)
    try:
        os.killpg(process.pid, signal.SIGKILL)
        record.append(dict(process=name, signal='SIGKILL stragglers', returncode=None))
    except ProcessLookupError:
        pass


def load_grid(map_yaml):
    import numpy as np
    from PIL import Image
    import yaml
    meta = yaml.safe_load(map_yaml.read_text())
    pixels = np.flipud(np.asarray(Image.open(map_yaml.parent/meta['image']).convert('L')))
    occupancy = (255-pixels.astype(float))/255
    grid = np.where(occupancy > meta['occupied_thresh'], 100,
                    np.where(occupancy < meta['free_thresh'], 0, -1))
    return grid, meta['resolution'], tuple(meta['origin'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True, type=Path, help='NEW evidence directory')
    p.add_argument('--initial-pose', nargs=3, type=float, default=[0., 0., 0.],
                   metavar=('X', 'Y', 'YAW'),
                   help='Fresh spawn pose in saved-map coordinates. Accepted only when the '
                        'saved map fits the world SDF at identity (checked automatically).')
    p.add_argument('--goal', action='append', nargs=3, type=float, required=True,
                   metavar=('X', 'Y', 'YAW'))
    p.add_argument('--max-sim-seconds', type=float, default=900)
    p.add_argument('--max-wall-seconds', type=float, default=1800)
    p.add_argument('--max-goals', type=int, default=30)
    p.add_argument('--startup-timeout', type=float, default=300,
                   help='Wall seconds allowed for each stack to reach lifecycle active')
    p.add_argument('--goal-clearance', type=float, default=.19,
                   help='Saved-map clearance required at each coordinate goal (m)')
    p.add_argument('--max-localization-error', type=float, nargs=2, default=[.15, .15],
                   metavar=('XY_M', 'YAW_RAD'),
                   help='Gross-mislocalization gate versus simulator truth between goals')
    p.add_argument('--mapping-args', nargs='*', default=[],
                   help='Extra exploration_mapping.launch.py arguments, e.g. rotation_shim:=false')
    p.add_argument('--navigation-args', nargs='*', default=[],
                   help='Extra navigation.launch.py arguments, e.g. rotation_shim:=false')
    a = p.parse_args()
    if not all(math.isfinite(v) for pose in [a.initial_pose]+a.goal for v in pose):
        p.error('poses must be finite')
    if a.goal_clearance < .19:
        p.error('goal clearance below the explorer clearance (0.19 m) is not allowed')
    existing = running_stack_processes()
    if existing:
        p.error(f'Stop existing simulation/navigation processes first: {existing}')

    output = a.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output/'arguments.json').write_text(json.dumps(vars(a) | {'output': str(output)}, indent=2)+'\n')
    world = ROOT/'worlds/office.world'
    map_yaml = output/'map/office_explored.yaml'
    summary = dict(started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), stages=[], cleanup=[],
                   result='RUNNING', limitation='Workflow completion is not full-office coverage.')

    def save_summary():
        (output/'workflow_summary.json').write_text(json.dumps(summary, indent=2)+'\n')

    def stage(name, status, started, **data):
        summary['stages'].append(dict(stage=name, status=status,
                                      wall_s=round(time.monotonic()-started, 1), **data))
        save_summary()
        print(f'[workflow] {name}: {status} {data if data else ""}', flush=True)

    streams = []
    stack = child = None
    stack_name = None

    def launch(command, name):
        stream = (output/name).open('x')
        streams.append(stream)
        (output/(name+'.command.json')).write_text(json.dumps(command)+'\n')
        # A runner started as a background job inherits SIGINT=SIG_IGN; ros2 launch
        # would then ignore the shutdown request. Restore default handling in children.
        return subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True,
                                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))

    def run(command, name, timeout):
        nonlocal child
        child = launch(command, name)
        try:
            code = child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            raise RuntimeError(f'{name} exceeded {timeout:.0f} wall s; inspect saved log')
        child = None
        return code

    def wait_for_log(name, text, count, timeout, process):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(f'{name} exited with {process.returncode} during startup')
            if (output/name).read_text(errors='replace').count(text) >= count:
                return
            time.sleep(2)
        raise RuntimeError(f'{name}: "{text}" x{count} not seen within {timeout:.0f} wall s')

    def localization_gate(label):
        x, y = a.max_localization_error
        for attempt in range(3):
            report = output/f'{label}_try{attempt+1}.json'
            code = run([sys.executable, str(ROOT/'scripts/check_localization.py'), '--map', str(map_yaml),
                        '--output', str(report), '--max-xy-error', str(x), '--max-yaw-error', str(y)],
                       f'{label}_try{attempt+1}.log', 90)
            if code == 0:
                return json.loads(report.read_text())
            time.sleep(5)  # AMCL may still be converging after activation.
        raise RuntimeError(f'Localization gate {label} failed; see {report}')

    try:
        # 1. Mapping stack (Gazebo + SLAM Toolbox + Nav2) and autonomous exploration.
        t = time.monotonic()
        stack_name = 'mapping.log'
        stack = launch(['ros2', 'launch', 'team13_simulation', 'exploration_mapping.launch.py',
                        'gui:=false', 'rviz:=false', *a.mapping_args], stack_name)
        wait_for_log(stack_name, 'Managed nodes are active', 1, a.startup_timeout, stack)
        stage('mapping_stack_active', 'ok', t)

        t = time.monotonic()
        code = run(['ros2', 'run', 'team13_simulation', 'frontier_explorer.py', '--validated-live-slam',
                    '--output', str(output/'exploration'), '--max-sim-seconds', str(a.max_sim_seconds),
                    '--max-wall-seconds', str(a.max_wall_seconds), '--max-goals', str(a.max_goals)],
                   'explorer.log', a.max_wall_seconds+180)
        explored = json.loads((output/'exploration/summary.json').read_text())
        keys = ('navigation_succeeded', 'navigation_failed', 'navigation_canceled', 'stop_reason')
        # Recorded, not fatal: the saved map is independently gated by the alignment fit.
        bonds = (output/stack_name).read_text(errors='replace').count('CRITICAL FAILURE')
        stage('exploration', 'ok' if code == 0 and explored['navigation_succeeded'] >= 1 else 'failed',
              t, exit_code=code, nav2_bond_failures=bonds, **{k: explored[k] for k in keys})
        if code != 0 or explored['navigation_succeeded'] < 1:
            raise RuntimeError('Exploration did not finish cleanly with a successful goal')

        # 2. Save while SLAM is still running, then measure alignment and coverage.
        t = time.monotonic()
        if run(['ros2', 'run', 'team13_simulation', 'save_exploration_map.py', '--output',
                str(output/'map')], 'save.log', 120):
            raise RuntimeError('Map save failed')
        stage('map_saved', 'ok', t, map=str(map_yaml))
        t = time.monotonic()
        code = run([sys.executable, str(ROOT/'scripts/evaluate_coverage.py'), '--world', str(world),
                    '--map', str(map_yaml), '--fit-alignment'], 'coverage_report.json', 180)
        if code:
            raise RuntimeError('Saved map does not fit the world at identity; '
                               'initial pose cannot be assumed (see coverage_report.json)')
        coverage = json.loads((output/'coverage_report.json').read_text())
        stage('coverage_and_alignment', 'ok', t,
              reachable_observed_fraction=coverage['reachable_observed_fraction'],
              identity_within_one_cell=coverage['alignment_fit']['identity']['within_one_map_cell'])

        # 3. Validate every coordinate goal on the saved map before any motion.
        grid, resolution, origin = load_grid(map_yaml)
        unsafe = [g for g in a.goal if not point_is_clear(grid, resolution, origin, g[:2], a.goal_clearance)]
        if unsafe:
            raise RuntimeError(f'Goals not in known-free space with {a.goal_clearance} m clearance: {unsafe}')

        # 4. Shut mapping down completely before the fresh localization simulation.
        t = time.monotonic()
        stop_process(stack, stack_name, summary['cleanup'])
        stack = None
        leftover = running_stack_processes()
        if leftover:
            raise RuntimeError(f'Mapping processes survived shutdown: {leftover}')
        stage('mapping_shutdown', 'ok', t)

        # 5. Fresh simulation with map_server + AMCL + Nav2 (no SLAM).
        t = time.monotonic()
        x, y, yaw = a.initial_pose
        stack_name = 'localization.log'
        stack = launch(['ros2', 'launch', 'team13_simulation', 'navigation.launch.py', 'start_gazebo:=true',
                        'gui:=false', 'rviz:=false', f'map:={map_yaml}', 'set_initial_pose:=true',
                        f'initial_x:={x}', f'initial_y:={y}', f'initial_yaw:={yaw}', *a.navigation_args],
                       stack_name)
        wait_for_log(stack_name, 'Managed nodes are active', 2, a.startup_timeout, stack)
        stage('localization_stack_active', 'ok', t)
        t = time.monotonic()
        gate = localization_gate('localization_gate_initial')
        stage('localization_gate_initial', 'ok', t, **gate['localization_error_vs_simulator_truth'],
              scan_match=gate['scan_alignment']['matched_fraction'])

        # 6. Coordinate goals, each followed by a localization/graph gate.
        for i, (gx, gy, gyaw) in enumerate(a.goal, 1):
            t = time.monotonic()
            trial = output/f'goal_{i:02d}'
            run([sys.executable, str(ROOT/'docs/test_results/nav003/record_trial.py'), '--out', str(trial),
                 '--trial', f'DEMO-{i:02d}', '--x', str(gx), '--y', str(gy), '--yaw', str(gyaw),
                 '--execute'], f'goal_{i:02d}.log', 1000)
            with (trial/'summary.csv').open() as stream:
                row = next(csv.DictReader(stream))
            data = {k: row[k] for k in ('navigation_status', 'elapsed_sim_s', 'planned_length_m',
                                        'xy_error_m', 'yaw_error_rad', 'recovery_count_max_observed')}
            if 'CRITICAL FAILURE' in (output/stack_name).read_text(errors='replace'):
                stage(f'goal_{i:02d}', 'failed', t, **data)
                raise RuntimeError('Nav2 lifecycle manager reported a bond failure/reset')
            if row['navigation_status'] != '4' or row['xy_error_m'] == '':
                stage(f'goal_{i:02d}', 'failed', t, **data)
                raise RuntimeError(f'Goal {i} lacks success or final-pose metrics')
            gate = localization_gate(f'localization_gate_goal_{i:02d}')
            stage(f'goal_{i:02d}', 'ok', t, **data,
                  amcl_vs_truth_xy_m=gate['localization_error_vs_simulator_truth']['xy_m'])
        summary['result'] = 'COMPLETED'
        print(f'Demonstration sequence completed; evidence: {output}')
    except BaseException as error:  # Record, clean up, and re-raise (including Ctrl-C).
        summary['result'] = 'FAILED'
        summary['error'] = f'{type(error).__name__}: {error}'
        raise
    finally:
        if child is not None:
            stop_process(child, 'active child', summary['cleanup'])
        stop_process(stack, stack_name, summary['cleanup'])
        summary['leftover_processes_after_cleanup'] = running_stack_processes()
        summary['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        save_summary()
        for stream in streams:
            stream.close()


if __name__ == '__main__':
    main()
