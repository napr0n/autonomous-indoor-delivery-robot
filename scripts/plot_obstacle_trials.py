#!/usr/bin/env python3
"""Figures and a summary table from recorded obstacle trials (scripts/obstacle_trial.py).

Reads only saved run files; draws nothing that was not recorded. Usage:
  plot_obstacle_trials.py --runs ~/team13_ws/sim2real_20261123 --figures docs/figures/sim2real \
      --table docs/test_results/sim2real_20261123/trials.csv
"""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrow, Rectangle  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / 'deployment/src/team13_robot_bringup/maps/office_explored_20261123.yaml'
DEST = ROOT / 'deployment/src/team13_mission_control/config/destinations.yaml'


def load_jsonl(path):
    return [json.loads(line) for line in path.open()] if path.exists() else []


def draw_map(ax, xlim=(-3.15, 3.15), ylim=(-2.6, 2.65)):
    meta = yaml.safe_load(MAP.read_text())
    img = np.asarray(Image.open(MAP.parent / meta['image']).convert('L'))
    h, w = img.shape
    ox, oy = meta['origin'][:2]
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper',
              extent=(ox, ox + w * meta['resolution'], oy, oy + h * meta['resolution']), zorder=0)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.set_xlabel('map x (m)')
    ax.set_ylabel('map y (m)')


def draw_costmap(ax, npz, alpha=0.55):
    data = np.load(npz)
    grid = data['data'].astype(float)
    res = float(data['resolution'])
    ox, oy = data['origin']
    rgba = np.zeros(grid.shape + (4,))
    lethal = grid >= 99
    inflated = (grid > 0) & (grid < 99)
    rgba[inflated] = (1.0, 0.65, 0.0, 0.35 * alpha / 0.55)
    rgba[lethal] = (0.85, 0.0, 0.0, alpha)
    ax.imshow(rgba, origin='lower', extent=(ox, ox + grid.shape[1] * res, oy, oy + grid.shape[0] * res),
              zorder=1, interpolation='nearest')


def trial(directory):
    s = json.loads((directory / 'trial_summary.json').read_text())
    marks = {m['label']: m for m in load_jsonl(directory / 'markers.jsonl')}
    t0 = marks.get('test_leg_start', {}).get('sim_s', 0)
    t1 = marks.get('test_leg_end', {}).get('sim_s', math.inf)
    truth = [t for t in load_jsonl(directory / 'truth.jsonl') if t0 <= t['sim_s'] <= t1]
    plans = [p for p in load_jsonl(directory / 'plans.jsonl') if t0 <= p['sim_s'] <= t1]
    return s, marks, truth, plans, t0, t1


def obstacle_patches(ax, summary, removed=False):
    for o in summary['obstacles']:
        (cx, cy), (sx, sy) = o['center'], o['size']
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fc='none' if removed else '#f28e2b',
                               ec='#b85c00', lw=1.2, ls='--' if removed else '-', zorder=4,
                               label=('removed obstacle (position)' if removed else 'unexpected obstacle (not in map)')))


def destinations(ax, names=('Home', 'Hallway', 'South Room', 'North Room')):
    for d in yaml.safe_load(DEST.read_text())['destinations']:
        if d['name'] in names:
            ax.add_patch(FancyArrow(d['x'], d['y'], 0.22 * math.cos(d['yaw']), 0.22 * math.sin(d['yaw']),
                                    width=0.012, head_width=0.07, head_length=0.06, color='#1f3b73', zorder=6))
            ax.text(d['x'] + 0.06, d['y'] - 0.16, d['name'], fontsize=7, color='#1f3b73', zorder=6)


def path_xy(points):
    return [p[0] for p in points], [p[1] for p in points]


def fig_destinations(out):
    fig, ax = plt.subplots(figsize=(7.5, 6.3))
    draw_map(ax)
    destinations(ax)
    ax.set_title('Named destinations on the validated saved map (2026-11-23)\n'
                 'map frame = world frame; arrows show goal heading', fontsize=10)
    ax.text(-3.1, 2.53, 'map top edge y = 2.50 m: north wall not in map', fontsize=7, color='#a00000')
    fig.tight_layout()
    fig.savefig(out / 'fig_s1_named_destinations.png', dpi=170)
    plt.close(fig)


def fig_trials(runs, out, ids, title, name, costmap_label=None, before_after=False, removal=False):
    fig, axes = plt.subplots(1, len(ids), figsize=(6.2 * len(ids), 5.6), squeeze=False)
    for ax, tid in zip(axes[0], ids):
        directory = next((d for d in sorted(runs.glob(f'{tid}_*')) if d.is_dir()), None)
        if directory is None or not (directory / 'trial_summary.json').exists():
            ax.set_visible(False)
            continue
        s, marks, truth, plans, t0, _ = trial(directory)
        draw_map(ax, xlim=(-1.9, 1.2), ylim=(-0.8, 1.75))
        snapshot = None
        if costmap_label:
            snapshot = next(iter(sorted(directory.glob(f'costmap_global_{costmap_label}*.npz'))), None)
            if snapshot:
                draw_costmap(ax, snapshot)
        obstacle_patches(ax, s, removed=removal)
        baseline = next((d for d in sorted(runs.glob('A1_*')) if d.is_dir()), None)
        if baseline is not None and s['scenario'] != 'baseline':
            base_plans = trial(baseline)[3]
            if base_plans:
                ax.plot(*path_xy(base_plans[0]['points']), ':', color='#555555', lw=1.3, zorder=5,
                        label='A1 baseline plan (no obstacle)')
        if plans:
            spawn = s.get('dynamic_trigger') or {}
            detect = (s.get('first_detection_sim_s') or {})
            t_detect = min([v for k, v in detect.items() if k.startswith('global_marked')], default=None)
            t_spawn = next((m['sim_s'] for m in spawn.values() if isinstance(m, dict) and 'sim_s' in m), None)
            if before_after and t_detect is not None and t_spawn is not None:
                # The /global_costmap/costmap topic (1 Hz) lags the planner's internal costmap, so
                # "before" is the last plan computed before the obstacle existed.
                before = [p for p in plans if p['sim_s'] < t_spawn]
                after = [p for p in plans if p['sim_s'] >= t_detect]
                if before:
                    ax.plot(*path_xy(before[-1]['points']), '--', color='#4e79a7', lw=1.6,
                            label=f'last plan before obstacle appeared (t={before[-1]["sim_s"]:.1f} s)', zorder=5)
                if after:
                    ax.plot(*path_xy(after[0]['points']), '--', color='#e15759', lw=1.6,
                            label=f'first plan after global costmap marked it (t={after[0]["sim_s"]:.1f} s)',
                            zorder=5)
            else:
                ax.plot(*path_xy(plans[0]['points']), '--', color='#4e79a7', lw=1.4,
                        label=f'first plan of test leg ({plans[0]["length_m"]:.2f} m)', zorder=5)
            for key, m in spawn.items():
                if isinstance(m, dict) and m.get('robot_truth'):
                    rx, ry, _ = m['robot_truth']
                    ax.plot(rx, ry, 'D', color='#b85c00', ms=6, zorder=7,
                            label=f'robot when obstacle appeared ({m["robot_to_obstacle_m"]:.2f} m gap)')
        if truth:
            ax.plot([t['x'] for t in truth], [t['y'] for t in truth], color='#59a14f', lw=2.0,
                    label='executed trajectory (simulator truth)', zorder=6)
        destinations(ax, names=('Hallway', 'North Room'))
        leg = s.get('test_leg') or {}
        clear = s.get('min_obstacle_clearance_m') or {}
        clear_text = ', '.join(f'{v:.3f} m' for v in clear.values()) or 'n/a'
        ax.set_title(f'{tid} ({s["scenario"]}): {leg.get("state")} in {leg.get("duration_wall_s")} s, '
                     f'Nav2 recovery count {leg.get("recoveries")}\nmin. obstacle clearance {clear_text}; '
                     f'contact: {s.get("contact_detected")}', fontsize=8.5)
        if snapshot is not None:
            ax.text(-1.85, -0.75, f'global costmap snapshot: {snapshot.stem.replace("costmap_global_", "")}\n'
                    'red = lethal/inscribed, orange = inflated', fontsize=6.5, zorder=8,
                    bbox=dict(fc='white', ec='none', alpha=0.8))
        ax.legend(fontsize=6.3, loc='upper right', framealpha=0.85)
    fig.suptitle(title + '  [Gazebo simulation, saved map unchanged]', fontsize=10.5)
    fig.tight_layout()
    fig.savefig(out / name, dpi=160)
    plt.close(fig)


def fig_removal(runs, out):
    directory = next((d for d in sorted(runs.glob('E1_*')) if d.is_dir()), None)
    if directory is None:
        return
    s, *_ = trial(directory)
    fig, axes = plt.subplots(1, 2, figsize=(11, 5))
    for ax, label, title in ((axes[0], 'before_leg', 'obstacle present: marked in global costmap'),
                             (axes[1], 'after_removal', 'obstacle deleted: cells cleared by LiDAR ray tracing')):
        draw_map(ax, xlim=(-1.9, 1.2), ylim=(-0.8, 1.75))
        snap = directory / f'costmap_global_{label}.npz'
        if snap.exists():
            draw_costmap(ax, snap)
        obstacle_patches(ax, s, removed=(label == 'after_removal'))
        ax.set_title(title, fontsize=9)
        ax.legend(fontsize=7, loc='upper right')
    r = (s.get('removal') or {}).get('obstacle_e', {})
    fig.suptitle(f'E1 obstacle removal: global costmap cleared to baseline in {r.get("wall_s_to_clear")} s '
                 f'(lethal cells in the area {s["pre_leg_detection"]["obstacle_e"]["lethal_cells"]} -> '
                 f'{r.get("lethal_cells_after")}, baseline {r.get("baseline_lethal_cells")} from partition '
                 'inflation)  [simulation]', fontsize=9.5)
    fig.tight_layout()
    fig.savefig(out / 'fig_s6_removal_costmap_clearing.png', dpi=160)
    plt.close(fig)


def table(runs, path):
    rows = []
    for directory in sorted(runs.glob('*_*/')):
        f = directory / 'trial_summary.json'
        if not f.exists():
            continue
        s = json.loads(f.read_text())
        leg = s.get('test_leg') or {}
        det = s.get('first_detection_sim_s') or {}
        trig = s.get('dynamic_trigger') or {}
        gap = next((v.get('robot_to_obstacle_m') for v in trig.values() if isinstance(v, dict)), '')
        loc = s.get('localization_after_test_leg') or {}
        removal = next(iter((s.get('removal') or {}).values()), {})
        _s, _m, truth, _p, _t0, _t1 = trial(directory) if leg else (None, None, [], None, None, None)
        displacement = (round(max(math.hypot(t['x'] - truth[0]['x'], t['y'] - truth[0]['y']) for t in truth), 3)
                        if truth else '')
        path_len = (round(sum(math.hypot(b['x'] - a['x'], b['y'] - a['y']) for a, b in zip(truth, truth[1:])), 3)
                    if truth else '')
        bt = 'hardware (no Spin/BackUp)' if any('hw_no_motion' in a for a in s.get('navigation_args', [])) else 'default'
        rows.append(dict(
            trial=directory.name, scenario=s['scenario'], behavior_tree=bt, result=s['result'],
            pre_leg=(s.get('pre_leg') or {}).get('state'), test_leg_state=leg.get('state'),
            duration_wall_s=leg.get('duration_wall_s'), recoveries=leg.get('recoveries'),
            final_xy_error_truth_m=leg.get('final_xy_error_truth_m'),
            final_yaw_error_truth_rad=leg.get('final_yaw_error_truth_rad'),
            amcl_vs_truth_after_m=round(loc['xy_m'], 3) if loc.get('xy_m') is not None else '',
            executed_path_m=path_len, max_displacement_from_leg_start_m=displacement,
            spawn_gap_m=gap,
            scan_detect_after_spawn_s=_after(det, trig, 'scan'),
            local_costmap_after_spawn_s=_after(det, trig, 'local_marked'),
            global_costmap_after_spawn_s=_after(det, trig, 'global_marked'),
            removal_clear_wall_s=removal.get('wall_s_to_clear', ''),
            min_obstacle_clearance_m=';'.join(f'{v}' for v in (s.get('min_obstacle_clearance_m') or {}).values()),
            min_wall_clearance_m=s.get('min_wall_or_furniture_clearance_m'),
            contact=s.get('contact_detected'), map_unchanged=s.get('map_file_unchanged'),
            map_topic_unchanged=(s.get('map_topic') or {}).get('unchanged'),
            bond_failures=s.get('nav2_bond_failures'), error=s.get('error') or ''))
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return rows


def _after(det, trig, prefix):
    spawn = next((v['sim_s'] for v in trig.values() if isinstance(v, dict) and 'sim_s' in v), None)
    t = next((v for k, v in det.items() if k.startswith(prefix)), None)
    return round(t - spawn, 1) if spawn is not None and t is not None else ''


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--runs', type=Path, default=Path.home() / 'team13_ws/sim2real_20261123')
    p.add_argument('--figures', type=Path, default=ROOT / 'docs/figures/sim2real')
    p.add_argument('--table', type=Path, default=ROOT / 'docs/test_results/sim2real_20261123/trials.csv')
    a = p.parse_args()
    a.figures.mkdir(parents=True, exist_ok=True)
    a.table.parent.mkdir(parents=True, exist_ok=True)
    fig_destinations(a.figures)
    fig_trials(a.runs, a.figures, ['A1', 'A2'], 'Test A — baseline: Hallway -> North Room, no unexpected obstacle',
               'fig_s2_baseline.png')
    fig_trials(a.runs, a.figures, ['B1', 'B2'], 'Test B — stationary unexpected obstacle on the original route',
               'fig_s3_static_obstacle.png', costmap_label='at_detection')
    fig_trials(a.runs, a.figures, ['C1', 'C2b'], 'Test C — obstacle introduced during navigation: plans before/after detection',
               'fig_s4_dynamic_obstacle.png', costmap_label='end_of_test_leg', before_after=True)
    fig_trials(a.runs, a.figures, ['B3', 'C3'], 'Hardware behavior tree (no Spin/BackUp) run in simulation: '
               'static and dynamic obstacles', 'fig_s7_hardware_bt_obstacles.png', costmap_label='end_of_test_leg')
    fig_trials(a.runs, a.figures, ['D1', 'D2'], 'Test D — only doorway to North Room blocked (D2: hardware behavior tree)',
               'fig_s5_blocked_route.png', costmap_label='before_leg')
    fig_removal(a.runs, a.figures)
    rows = table(a.runs, a.table)
    print(f'{len(rows)} trials -> {a.table}; figures in {a.figures}')


if __name__ == '__main__':
    main()
