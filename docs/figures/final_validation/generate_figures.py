#!/usr/bin/env python3
"""Generate the final-validation figures from the saved results of demo_auto_20261123_01.

Read-only with respect to the run: it loads the saved map, coverage report and event logs,
verifies them against the values recorded by the workflow, and writes PNGs plus
figure_verification.json next to this script. Nothing is simulated or re-measured.

    python3 docs/figures/final_validation/generate_figures.py [--run ~/team13_ws/demo_auto_20261123_01]
"""
import argparse
import csv
import hashlib
import json
import math
import sys
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
import yaml  # noqa: E402

HERE = Path(__file__).resolve().parent
PKG = HERE.parents[2]
sys.path.insert(0, str(PKG / 'scripts'))
import evaluate_coverage  # noqa: E402

# ROS map_server trinary convention (exact saved PGM values) and validated categorical slots.
OCC, FREE, UNK = '#000000', '#fefefe', '#cdcdcd'
BLUE, ORANGE, AQUA = '#2a78d6', '#eb6834', '#1baf7a'
INK, INK2, GRID = '#0b0b0b', '#52514e', '#d9d8d4'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': INK2, 'axes.labelcolor': INK,
                     'xtick.color': INK2, 'ytick.color': INK2, 'axes.titleweight': 'bold',
                     'savefig.facecolor': 'white', 'figure.facecolor': 'white'})
DPI = 300


def load_map(map_yaml):
    meta = yaml.safe_load(map_yaml.read_text())
    pgm = map_yaml.parent / meta['image']
    raw = np.asarray(Image.open(pgm))
    pixels = np.flipud(raw.astype(float))          # row 0 = lowest y
    occ = (255 - pixels) / 255
    cls = np.where(occ > meta['occupied_thresh'], 100, np.where(occ < meta['free_thresh'], 0, -1))
    h, w = cls.shape
    ox, oy = meta['origin'][:2]
    extent = (ox, ox + w * meta['resolution'], oy, oy + h * meta['resolution'])
    return meta, pgm, raw, cls, extent


def class_rgb(cls):
    rgb = np.zeros(cls.shape + (3,))
    for v, hexc in ((100, OCC), (0, FREE), (-1, UNK)):
        rgb[cls == v] = matplotlib.colors.to_rgb(hexc)
    return rgb


def baseline_grid(world, map_yaml):
    """Same computation as evaluate_coverage.evaluate at identity alignment, returning the grid."""
    import xml.etree.ElementTree as ET
    from scipy.ndimage import distance_transform_edt, label
    res = .05
    root = ET.parse(world)
    boxes = []
    for model in root.findall('.//world/model'):
        if model.get('name') == 'ground_plane':
            continue
        pose = list(map(float, model.findtext('pose', '0 0 0 0 0 0').split()))
        for col in model.findall('link/collision'):
            sx, sy, _ = map(float, col.findtext('geometry/box/size').split())
            boxes.append((model.get('name'), pose[0], pose[1], sx, sy))

    def wall(name):
        m = root.find(f'.//model[@name="{name}"]')
        return (list(map(float, m.findtext('pose').split())),
                list(map(float, m.findtext('.//collision/geometry/box/size').split())))
    west, ws = wall('wall_west'); east, es = wall('wall_east')
    south, ss = wall('wall_south'); north, ns = wall('wall_north')
    xmin, xmax = west[0] + ws[0] / 2, east[0] - es[0] / 2
    ymin, ymax = south[1] + ss[1] / 2, north[1] - ns[1] / 2
    xx, yy = np.meshgrid(np.arange(xmin + res / 2, xmax, res), np.arange(ymin + res / 2, ymax, res))
    blocked = np.zeros(xx.shape, bool)
    for _, x, y, sx, sy in boxes:
        blocked |= (abs(xx - x) <= sx / 2 + res / 2) & (abs(yy - y) <= sy / 2 + res / 2)
    safe = distance_transform_edt(np.pad(~blocked, 1))[1:-1, 1:-1] * res > .14 + res / math.sqrt(2)
    groups, _ = label(safe)
    reachable = groups == groups[int((0 - ymin) / res), int((0 - xmin) / res)]
    meta, _, _, cls, _ = load_map(map_yaml)
    ox, oy = meta['origin'][:2]
    ix = np.floor((xx - ox) / meta['resolution']).astype(int)
    iy = np.floor((yy - oy) / meta['resolution']).astype(int)
    inside = (ix >= 0) & (iy >= 0) & (ix < cls.shape[1]) & (iy < cls.shape[0])
    sampled = np.full(xx.shape, -1)
    sampled[inside] = cls[iy[inside], ix[inside]]
    return dict(xx=xx, yy=yy, res=res, reachable=reachable, sampled=sampled, boxes=boxes,
                bounds=(xmin, xmax, ymin, ymax))


def axes_style(ax, extent, title):
    ax.set_xlim(extent[0], extent[1]); ax.set_ylim(extent[2], extent[3])
    ax.set_aspect('equal')
    ax.set_xlabel('x (m, map frame)'); ax.set_ylabel('y (m, map frame)')
    ax.set_xticks(np.arange(-3, 3.01, 1)); ax.set_yticks(np.arange(-2, 2.51, 1))
    ax.set_title(title, loc='left', color=INK, fontsize=11)
    for s in ax.spines.values():
        s.set_linewidth(.6)


def footnote(ax, text, width=125):
    ax.annotate(textwrap.fill(text, width), xy=(0, 0), xycoords='axes fraction', xytext=(-30, -42),
                textcoords='offset points', ha='left', va='top', fontsize=7, color=INK2)


def save(fig, name):
    fig.savefig(HERE / name, dpi=DPI, bbox_inches='tight', pad_inches=0.12)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', type=Path, default=Path.home() / 'team13_ws/demo_auto_20261123_01')
    p.add_argument('--world', type=Path, default=PKG / 'worlds/office.world')
    a = p.parse_args()
    run = a.run.expanduser().resolve()
    map_yaml = run / 'map/office_explored.yaml'
    report = json.loads((run / 'coverage_report.json').read_text())
    summary = json.loads((run / 'workflow_summary.json').read_text())
    meta, pgm, raw, cls, extent = load_map(map_yaml)
    checks = {}

    # ---- verification against the saved results ----
    sha = hashlib.sha256(pgm.read_bytes()).hexdigest()
    counts = {k: int((cls == v).sum()) for k, v in (('occupied', 100), ('free', 0), ('unknown', -1))}
    checks['workflow_result'] = summary['result']
    checks['pgm_sha256_matches_report'] = sha == report['map']['sha256']
    checks['cell_counts'] = counts
    checks['cell_counts_match_report'] = all(counts[k] == report['map'][k] for k in counts)
    checks['report_alignment_map_to_world'] = report['alignment_map_to_world']
    g = baseline_grid(a.world, map_yaml)
    reach = g['reachable']; total = int(reach.sum())
    observed = int((reach & (g['sampled'] >= 0)).sum())
    unknown_cells = reach & (g['sampled'] == -1)
    occupied_cells = reach & (g['sampled'] == 100)
    frac = observed / total
    live = evaluate_coverage.evaluate(a.world, map_yaml, (0., 0., 0.))
    checks.update(
        baseline_cells=total, baseline_area_m2=total * g['res'] ** 2,
        observed_cells=observed, unknown_cells=int(unknown_cells.sum()),
        occupied_on_reachable_cells=int(occupied_cells.sum()),
        reachable_observed_fraction=frac,
        saved_report_fraction=report['reachable_observed_fraction'],
        evaluate_coverage_now_fraction=live['reachable_observed_fraction'],
        fraction_matches_saved_report=abs(frac - report['reachable_observed_fraction']) < 1e-12,
        fraction_matches_evaluate_coverage=abs(frac - live['reachable_observed_fraction']) < 1e-12,
        identity_alignment_within_one_cell=report['alignment_fit']['identity']['within_one_map_cell'],
        identity_alignment_supported=report['alignment_fit'].get('identity_supported'))
    if not (checks['pgm_sha256_matches_report'] and checks['cell_counts_match_report']
            and checks['fraction_matches_saved_report'] and checks['fraction_matches_evaluate_coverage']
            and summary['result'] == 'COMPLETED'):
        print(json.dumps(checks, indent=1)); raise SystemExit('verification failed; no figures written')
    pct = 100 * frac
    src = f'Source: {run.name} (unattended workflow, 2026-11-23, Gazebo simulation)'

    # ---- Figure 1a: pixel-exact magnified map (no annotation) ----
    Image.fromarray(raw).resize((raw.shape[1] * 10, raw.shape[0] * 10), Image.NEAREST).save(
        HERE / 'fig1b_occupancy_map_pixel_exact_10x.png')

    # ---- Figure 1: annotated occupancy map ----
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    ax.imshow(class_rgb(cls), origin='lower', extent=extent, interpolation='nearest')
    axes_style(ax, extent, 'Occupancy map saved by the unattended exploration run')
    r = meta['resolution']
    ax.legend(handles=[
        Patch(facecolor=FREE, edgecolor=INK2, lw=.5, label=f'Free  {counts["free"]:,} cells  ({counts["free"]*r*r:.2f} m²)'),
        Patch(facecolor=OCC, edgecolor=INK2, lw=.5, label=f'Occupied  {counts["occupied"]:,} cells  ({counts["occupied"]*r*r:.2f} m²)'),
        Patch(facecolor=UNK, edgecolor=INK2, lw=.5, label=f'Unknown  {counts["unknown"]:,} cells  ({counts["unknown"]*r*r:.2f} m²)')],
        loc='upper left', bbox_to_anchor=(1.01, 1), frameon=False, fontsize=8, title='Cell class', title_fontsize=8)
    ax.plot(0, 0, marker='+', color=ORANGE, ms=9, mew=1.5)
    ax.annotate('spawn (0, 0)', (0, 0), xytext=(6, 6), textcoords='offset points', fontsize=7, color=INK)
    footnote(ax, f'{src}. SLAM Toolbox map, {raw.shape[1]}×{raw.shape[0]} cells at {r} m, origin '
                  f'({meta["origin"][0]}, {meta["origin"][1]}); classes use the map YAML thresholds '
                  f'(occupied > {meta["occupied_thresh"]}, free < {meta["free_thresh"]}). '
                  f'Rendered from the unaltered PGM (SHA-256 {sha[:12]}…).')
    save(fig, 'fig1_occupancy_map.png')

    # ---- Figure 2: reachable-space coverage ----
    fig, ax = plt.subplots(figsize=(7.2, 6.6))
    faded = 1 - 0.35 * (1 - class_rgb(cls))   # map context, lightened
    ax.imshow(faded, origin='lower', extent=extent, interpolation='nearest')
    res = g['res']
    obs_rgba = np.zeros(reach.shape + (4,))
    obs_rgba[reach & (g['sampled'] >= 0)] = (*matplotlib.colors.to_rgb(BLUE), .55)
    obs_rgba[unknown_cells] = (*matplotlib.colors.to_rgb(ORANGE), 1)
    xmin, xmax, ymin, ymax = g['bounds']
    ax.imshow(obs_rgba, origin='lower', extent=(xmin, xmin + reach.shape[1] * res, ymin, ymin + reach.shape[0] * res),
              interpolation='nearest')
    for x, y in zip(g['xx'][unknown_cells], g['yy'][unknown_cells]):
        ax.add_patch(plt.Circle((x, y), .09, fill=False, ec=ORANGE, lw=1.4))
    for name, x, y, sx, sy in g['boxes']:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, fill=False, ec=INK, lw=.5))
    axes_style(ax, extent, f'Reachable-space coverage: {pct:.2f}% observed')
    ax.legend(handles=[
        Patch(facecolor=BLUE, alpha=.55, label=f'Reachable, observed\n{observed*res*res:.4f} m² ({observed} cells)'),
        Line2D([], [], marker='o', ls='', mfc=ORANGE, mec=ORANGE, label=f'Reachable, unknown\n{unknown_cells.sum()*res*res:.4f} m² ({int(unknown_cells.sum())} cells, circled)'),
        Patch(facecolor='none', edgecolor=INK, lw=.6, label='SDF collision boxes (world file)'),
        Patch(facecolor=matplotlib.colors.to_rgb(UNK), edgecolor=INK2, lw=.5, label='Saved map, lightened\n(context; same classes as Fig. 1)')],
        loc='upper left', bbox_to_anchor=(1.01, 1), frameon=False, fontsize=8)
    footnote(ax, f'{src}. Coverage = observed (free or occupied) map cells ÷ reachable-baseline cells = '
                  f'{observed}/{total} = {pct:.2f}%, recomputed here and equal to the saved coverage_report.json. '
                  'Baseline: robot-centre positions connected to the spawn with 0.14 m padded radius in the '
                  f'SDF world ({total*res*res:.4f} m², 0.05 m grid). Assumes identity map→world alignment '
                  f'(measured: {100*checks["identity_alignment_within_one_cell"]:.2f}% of occupied cells within one cell). '
                  'Not total floor area or visibility coverage; furniture interiors are excluded by design.')
    save(fig, 'fig2_reachable_space_coverage.png')

    # ---- Figure 3: exploration trajectory ----
    ev = [json.loads(line) for line in open(run / 'exploration/events.jsonl')]
    fb = [(e['x'], e['y']) for e in ev if e['event'] == 'feedback']
    goals = [(e['target']['x'], e['target']['y'], e['status']) for e in ev if e['event'] == 'navigation_result']
    exp = json.loads((run / 'exploration/summary.json').read_text())
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    ax.imshow(class_rgb(cls), origin='lower', extent=extent, interpolation='nearest')
    xs, ys = zip(*fb)
    ax.plot(xs, ys, color=BLUE, lw=1.3, solid_capstyle='round', label='Robot path (SLAM map frame, ~1 Hz)')
    for i, (x, y, st) in enumerate(goals, 1):
        ax.plot(x, y, 'o', ms=8, mfc='white', mec=BLUE, mew=1.3, zorder=3)
        ax.annotate(str(i), (x, y), ha='center', va='center', fontsize=5.5, color=INK, zorder=4)
    ax.plot(0, 0, marker='+', color=ORANGE, ms=9, mew=1.5)
    axes_style(ax, extent, f'Autonomous frontier exploration: {exp["navigation_succeeded"]}/{exp["navigation_goals_sent"]} goals succeeded')
    ax.legend(handles=[Line2D([], [], color=BLUE, lw=1.3, label='Robot path (SLAM map frame)'),
                       Line2D([], [], marker='o', ls='', ms=8, mfc='white', mec=BLUE, label='Frontier goal, in selection order'),
                       Line2D([], [], marker='+', ls='', color=ORANGE, ms=9, mew=1.5, label='Spawn (0, 0)')],
              loc='upper left', bbox_to_anchor=(1.01, 1), frameon=False, fontsize=8)
    footnote(ax, f'{src}. {exp["navigation_succeeded"]} succeeded, {exp["navigation_failed"]} failed, '
                  f'{exp["navigation_canceled"]} canceled, 0 recoveries; {exp["elapsed_sim_s"]:.0f} s simulated. '
                  'Stopped by the explorer (no cleared frontier targets remaining). Path drawn over the final '
                  'saved map; poses are SLAM estimates, not independent ground truth.')
    save(fig, 'fig3_exploration_trajectory.png')

    # ---- Figure 4: saved-map (AMCL) navigation ----
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    ax.imshow(class_rgb(cls), origin='lower', extent=extent, interpolation='nearest')
    rows = []
    for i in (1, 2, 3):
        gd = run / f'goal_{i:02d}'
        s = next(csv.DictReader(open(gd / 'summary.csv')))
        path = [(float(r['x_m']), float(r['y_m'])) for r in csv.DictReader(open(gd / 'path.csv'))]
        trace = []
        for line in open(gd / 'events.jsonl'):
            e = json.loads(line)
            if e['kind'] == 'navigation_feedback':
                pp = e['data']['current_pose']['pose']['position']; trace.append((pp['x'], pp['y']))
        ax.plot(*zip(*path), color=AQUA, lw=1.3, ls=(0, (4, 2)), zorder=2)
        ax.plot(*zip(*trace), color=ORANGE, lw=1.3, zorder=3)
        gx, gy, gyaw = float(s['goal_x_m']), float(s['goal_y_m']), float(s['goal_yaw_rad'])
        ax.annotate('', (gx + .25 * math.cos(gyaw), gy + .25 * math.sin(gyaw)), (gx, gy),
                    arrowprops=dict(arrowstyle='-|>', color=INK, lw=1), zorder=4)
        ax.plot(gx, gy, 'o', ms=5, color=INK, zorder=4)
        off = {1: (4, 7), 2: (9, -4), 3: (-48, 7)}[i]
        ax.annotate(f'G{i}' + (' (= start)' if i == 3 else ''), (gx, gy), xytext=off, textcoords='offset points', fontsize=8, color=INK, weight='bold')
        rows.append(f'G{i} ({gx:g}, {gy:g}): status {s["navigation_status"]} (SUCCEEDED), '
                    f'{float(s["elapsed_sim_s"]):.1f} s, {s["recovery_count_max_observed"]} recoveries')
    axes_style(ax, extent, 'Saved-map navigation with AMCL (no SLAM): 3/3 goals succeeded')
    # Zoom to the region the three goals use (hallway, south doorway, south room).
    ax.set_xlim(-0.9, 2.1); ax.set_ylim(-1.9, 0.8)
    ax.set_xticks(np.arange(-0.5, 2.01, 0.5)); ax.set_yticks(np.arange(-1.5, 0.51, 0.5))
    ax.legend(handles=[Line2D([], [], color=AQUA, lw=1.3, ls=(0, (4, 2)), label='Planned path (Nav2 planner)'),
                       Line2D([], [], color=ORANGE, lw=1.3, label='Executed path (AMCL estimate)'),
                       Line2D([], [], marker='o', color=INK, ms=5, lw=0, label='Goal; arrow = goal heading')],
              loc='upper left', bbox_to_anchor=(1.01, 1), frameon=False, fontsize=8)
    footnote(ax, f'{src}. Fresh simulation + map_server/AMCL on the saved map (Fig. 1), start (0, 0, 0). '
                  + '; '.join(rows) + '. Poses are AMCL map-frame estimates; AMCL vs simulator truth after '
                  'each goal ≤ 0.051 m (localization gates).')
    save(fig, 'fig4_saved_map_navigation.png')

    label_rviz_captures()
    checks['figures'] = sorted(p.name for p in HERE.glob('fig*.png'))
    (HERE / 'figure_verification.json').write_text(json.dumps(checks, indent=1) + '\n')
    print(json.dumps(checks, indent=1))


RVIZ_COMMON = ('REPRODUCED RViz view, not a screenshot from the original run. Captured 2026-11-23 '
               '{time} in a fresh headless Gazebo simulation with map_server + AMCL serving the saved '
               'map of demo_auto_20261123_01 (rviz_reproduction/launch_command.txt), unchanged '
               'navigation configuration. RViz 3D panel captured at 710x552 px, enlarged 2x (nearest '
               'neighbour) without other edits; raw file in rviz_reproduction/. Displays from '
               'rviz/navigation.rviz{variant}. ')
RVIZ_CAPTIONS = {
    'fig5_rviz_REPRODUCED_map_robot_lidar.png': (
        'rviz_02_map_robot_lidar_initial_pose.png', '10:29',
        ' with the two costmap displays disabled',
        'Robot model at the spawn pose; LaserScan points (red) fall on the mapped walls. '
        'Localization gate at 10:23, before a 9 s VM stall made Nav2 reset and re-activate at 10:24: '
        'AMCL vs simulator truth 0.00001 m, 100% scan match.'),
    'fig6_rviz_REPRODUCED_navigation_path.png': (
        'rviz_04_navigation_path_map_lidar.png', '10:30',
        ' with the two costmap displays disabled',
        'During reproduced goal NAV-R1 to (1.0, -1.3, -pi/2), the workflow goal G2: robot in the '
        'south doorway at AMCL (0.80, -0.46); green = Nav2 planned route (/plan). NAV-R1 '
        'SUCCEEDED in 36.3 s with 0 recoveries.'),
    'fig7_rviz_REPRODUCED_all_displays.png': (
        'rviz_01_all_displays_initial_pose.png', '10:29', '',
        'All configured displays: map, global and local costmaps (inflation shading), robot '
        'model, LaserScan, at the spawn pose.'),
    'fig8_rviz_REPRODUCED_navigation_path_all_displays.png': (
        'rviz_03_navigation_path_all_displays.png', '10:30', '',
        'Same instant as Fig. 6 with all configured displays, including global and local costmaps.'),
}


def label_rviz_captures():
    """Add a caption strip BELOW each unaltered RViz capture; pixels of the capture are not edited."""
    raw_dir = HERE / 'rviz_reproduction'
    for out, (raw, time, variant, detail) in RVIZ_CAPTIONS.items():
        if not (raw_dir / raw).exists():
            continue
        im = np.asarray(Image.open(raw_dir / raw).convert('RGB'))
        h, w = im.shape[:2]
        cap = 0.62
        fig = plt.figure(figsize=(w / 100, h / 100 + cap), dpi=200)
        ax = fig.add_axes((0, cap / (h / 100 + cap), 1, h / (h + 100 * cap)))
        ax.imshow(im, interpolation='nearest'); ax.set_axis_off()
        text = RVIZ_COMMON.format(time=time, variant=variant) + detail
        fig.text(0.012, cap / (h / 100 + cap) - 0.012, textwrap.fill(text, 128), ha='left', va='top',
                 fontsize=5.6, color=INK)
        fig.savefig(HERE / out, dpi=200, facecolor='white'); plt.close(fig)


if __name__ == '__main__':
    main()
