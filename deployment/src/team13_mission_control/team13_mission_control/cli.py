"""Command-line tools for named destinations.

  team13_destinations list                    # offline: print configured destinations
  team13_destinations validate [--map M]      # offline: static map checks (no ROS graph)
  team13_goto "North Room"                    # ROS: send one mission to Nav2, print feedback
  team13_goto --dry-run "south_room"          # resolve the name only; nothing is sent

Exit codes of team13_goto: 0 SUCCEEDED; 1 any other mission outcome (FAILED, CANCELED,
TIMED_OUT, UNAVAILABLE, COMM_LOST, PAUSED); 2 unknown/invalid destination; 3 refused (by Nav2 or
by the local motion-gate preflight); 130 Ctrl-C. Ctrl-C requests cancellation; a software cancel
is not an emergency stop.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from . import destinations as destinations_module


def _default_map():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('team13_robot_bringup')) / 'maps/office_explored_20261123.yaml'
    except Exception:
        return (Path(__file__).resolve().parents[2] / 'team13_robot_bringup/maps/office_explored_20261123.yaml')


def destinations_main(argv=None):
    p = argparse.ArgumentParser(description='List or statically validate named destinations.')
    p.add_argument('command', choices=['list', 'validate'])
    p.add_argument('--destinations', type=Path, help='destinations YAML (default: installed file)')
    p.add_argument('--map', type=Path, help='saved map YAML (default: validated 2026-11-23 map)')
    p.add_argument('--robot-radius', type=float, default=0.14,
                   help='footprint radius incl. padding (m); simulation value 0.13 + 0.01')
    p.add_argument('--json', type=Path, help='write the validation report here')
    a = p.parse_args(argv)
    try:
        dset = destinations_module.load(a.destinations)
    except destinations_module.DestinationError as error:
        print(f'ERROR: {error}', file=sys.stderr)
        return 2
    if a.command == 'list':
        print(f'# {dset.source} (frame {dset.frame_id}, home "{dset.home}")')
        for d in dset.destinations.values():
            alias = f'  aliases: {", ".join(d.aliases)}' if d.aliases else ''
            print(f'{d.name:12s} x={d.x:+.3f} y={d.y:+.3f} yaw={d.yaw:+.4f} rad '
                  f'({math.degrees(d.yaw):+.0f} deg){alias}')
        return 0
    from .map_check import check
    ok, report = check(dset, a.map or _default_map(), a.robot_radius)
    for row in report['destinations']:
        print(f'{"PASS" if row["ok"] else "FAIL"}  {row["name"]:12s} free={row["known_free"]} '
              f'clearance={row["clearance_m"]} m reachable={row["reachable_from_home"]}')
    print(f'map sha256 {"matches" if report["map_sha256_matches_config"] else "DOES NOT MATCH"} '
          'destinations.yaml')
    print('STATIC CHECK ONLY: Nav2 planning and motion are verified separately.')
    if a.json:
        a.json.write_text(json.dumps(report, indent=2) + '\n')
    return 0 if ok else 1


def goto_main(argv=None):
    p = argparse.ArgumentParser(description='Send one named-destination mission to Nav2.')
    p.add_argument('destination', help='name or alias, e.g. "North Room"')
    p.add_argument('--destinations', type=Path)
    p.add_argument('--dry-run', action='store_true', help='resolve the name; send nothing')
    p.add_argument('--timeout', type=float, default=600.0, help='mission time limit (s)')
    p.add_argument('--server-wait', type=float, default=15.0, help='wait for Nav2 (s)')
    p.add_argument('--require-motion-gate', action='store_true',
                   help='hardware: refuse unless the motion gate reports motion permitted')
    p.add_argument('--heartbeat', action='store_true',
                   help='hardware: publish the operator heartbeat while this command runs')
    p.add_argument('--event-log', type=Path, help='append mission events (JSON lines)')
    a = p.parse_args(argv)
    try:
        dset = destinations_module.load(a.destinations)
        target = dset.lookup(a.destination)
    except destinations_module.DestinationError as error:
        print(f'ERROR: {error}', file=sys.stderr)
        return 2
    print(f'{target.name}: x={target.x} y={target.y} yaw={target.yaw} ({dset.frame_id})')
    if a.dry_run:
        return 0
    from .ros_adapter import MissionAdapter
    adapter = MissionAdapter(a.destinations, event_log=a.event_log, mission_timeout_s=a.timeout,
                             require_motion_gate=a.require_motion_gate, publish_heartbeat=a.heartbeat)
    adapter.start()
    try:
        deadline = time.monotonic() + a.server_wait
        while not adapter.status().get('connected') and time.monotonic() < deadline:
            adapter.touch()
            time.sleep(0.2)
        if a.require_motion_gate:  # let the gate status arrive before the preflight check
            gate_deadline = time.monotonic() + 3.0
            while adapter.status().get('motion_gate') is None and time.monotonic() < gate_deadline:
                adapter.touch()
                time.sleep(0.2)
        try:
            adapter.go_to(target.name).result(timeout=5)
        except Exception as error:
            print(f'REFUSED: {error}', file=sys.stderr)
            return 3
        last = 0.0
        while True:
            adapter.touch()
            s = adapter.status()
            for event in adapter.events():
                if event.get('kind') == 'state':
                    print(f'[{event["state"]}] {event.get("detail", "")}', flush=True)
            if s.get('state') in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'TIMED_OUT',
                                  'UNAVAILABLE', 'COMM_LOST', 'PAUSED') and s.get('mission_id'):
                break
            fb = s.get('feedback') or {}
            if fb and time.monotonic() - last >= 2.0:
                last = time.monotonic()
                print(f'  remaining {fb["distance_remaining_m"]:.2f} m, Nav2 ETA '
                      f'{fb["estimated_time_remaining_s"]:.0f} s, recoveries '
                      f'{fb["number_of_recoveries"]}, pose ({fb["x"]:.2f}, {fb["y"]:.2f})', flush=True)
            time.sleep(0.1)
        print(f'RESULT: {s["state"]} — {s.get("detail", "")}')
        return {'SUCCEEDED': 0, 'REJECTED': 3}.get(s['state'], 1)
    except KeyboardInterrupt:
        print('Ctrl-C: requesting cancellation (not an emergency stop)...', file=sys.stderr)
        adapter.cancel()
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and adapter.status().get('state') in ('SENDING', 'ACTIVE', 'CANCELING'):
            time.sleep(0.1)
        print(f'State after cancel: {adapter.status().get("state")}', file=sys.stderr)
        return 130
    finally:
        adapter.shutdown(cancel_active=False)


if __name__ == '__main__':
    sys.exit(goto_main())
