#!/usr/bin/env python3
"""Doorway case-study figure, drawn only from the recorded trial files in this repository.

Inputs (unchanged evidence, 2026-11-22/23 headless Gazebo simulation):
  docs/test_results/validation_20261123/doorway_trials.csv          per-trial status/recoveries
  docs/test_results/validation_20261123/doorway_{DR,DQ}/*/feedback_1hz.csv   Nav2 feedback poses
  docs/test_results/validation_20261122/workflow_run03/map/          map the series ran on

Output: docs/figures/portfolio/doorway_case_study.png

Nothing is simulated again. Poses are Nav2 feedback (AMCL map-frame estimates, ~1 Hz), not
simulator ground truth.

    python3 docs/figures/portfolio/generate_doorway_figure.py
"""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from PIL import Image  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
RESULTS = ROOT / 'docs/test_results/validation_20261123'
MAP_YAML = ROOT / 'docs/test_results/validation_20261122/workflow_run03/map/office_explored.yaml'
OUT = Path(__file__).resolve().parent / 'doorway_case_study.png'

HALLWAY = '#2a6fdb'
SOUTH = '#8a8a8a'
FAIL = '#d1342f'


def load_trials():
    with open(RESULTS / 'doorway_trials.csv', newline='') as f:
        return list(csv.DictReader(f))


def load_track(series, trial):
    path = RESULTS / f'doorway_{series}' / trial / 'feedback_1hz.csv'
    xs, ys = [], []
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            xs.append(float(row['x_m']))
            ys.append(float(row['y_m']))
    return np.array(xs), np.array(ys)


def draw_map(ax):
    meta = yaml.safe_load(MAP_YAML.read_text())
    img = np.asarray(Image.open(MAP_YAML.parent / meta['image']).convert('L'), dtype=float)
    res = meta['resolution']
    ox, oy = meta['origin'][:2]
    h, w = img.shape
    occ = (255 - img) / 255.0
    shade = np.full(img.shape, 0.99)
    shade[occ > meta['occupied_thresh']] = 0.0
    shade[(occ <= meta['occupied_thresh']) & (occ >= meta['free_thresh'])] = 0.80
    ax.imshow(shade, cmap='gray', vmin=0, vmax=1, origin='upper',
              extent=[ox, ox + w * res, oy, oy + h * res], interpolation='nearest')


def panel(ax, trials, series, title):
    draw_map(ax)
    ok = 0
    for t in trials:
        if t['series'] != series:
            continue
        succeeded = t['status'] == '4'
        ok += succeeded
        hallway = t['leg'].startswith('hallway')
        xs, ys = load_track(series, t['trial'])
        if len(xs) == 0:
            continue
        ax.plot(xs, ys, color=HALLWAY if hallway else SOUTH, lw=2.0 if hallway else 1.3,
                alpha=0.95 if hallway else 0.8, zorder=3)
        if not succeeded:
            ax.plot(xs[-1], ys[-1], 'x', color=FAIL, ms=13, mew=3.2, zorder=5)
    for gx, gy, label in ((-0.3, -1.1, 'south-room goal'), (-0.74, 0.41, 'hallway goal')):
        ax.plot(gx, gy, 'o', color='k', ms=7, zorder=6)
        ax.annotate(label, (gx, gy), xytext=(6, 6), textcoords='offset points', fontsize=9)
    ax.annotate('south doorway\n(hairpin)', (1.0, -0.65), xytext=(1.55, -0.15), fontsize=9,
                arrowprops=dict(arrowstyle='->', color='0.3'), color='0.2')
    n = sum(1 for t in trials if t['series'] == series)
    ax.set_title(f'{title}\n{ok}/{n} legs SUCCEEDED', fontsize=11)
    ax.set_xlim(-1.6, 2.2)
    ax.set_ylim(-1.9, 1.0)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m, map frame)')
    return ok, n


def main():
    trials = load_trials()
    fig, axes = plt.subplots(1, 3, figsize=(17, 5.6),
                             gridspec_kw=dict(width_ratios=[1, 1, 0.8]))
    panel(axes[0], trials, 'DR', 'Before: DWB forward_prune_distance 2.0 m (series DR)')
    axes[0].set_ylabel('y (m, map frame)')
    panel(axes[1], trials, 'DQ', 'After: prune 0.5 m + BT ack timeout 100 ms (series DQ)')

    ax = axes[2]
    order = ['DR', 'DM', 'DP', 'DQ']
    labels = ['DR\nbaseline', 'DM\nmin speeds', 'DP\nprune 0.5 m', 'DQ\n+ BT 100 ms']
    total = [sum(t['status'] == '4' for t in trials if t['series'] == s) for s in order]
    hall = [sum(t['status'] == '4' for t in trials if t['series'] == s and t['leg'].startswith('hallway'))
            for s in order]
    rec = [sum(int(t['recoveries'] or 0) for t in trials if t['series'] == s) for s in order]
    x = np.arange(len(order))
    ax.bar(x - 0.18, total, 0.36, color='#4c78a8', label='all legs (of 6)')
    ax.bar(x + 0.18, hall, 0.36, color=HALLWAY, alpha=0.55, label='hallway-bound legs (of 3)')
    for i in range(len(order)):
        ax.text(x[i] - 0.18, total[i] + 0.1, f'{total[i]}/6', ha='center', fontsize=9)
        ax.text(x[i] + 0.18, hall[i] + 0.1, f'{hall[i]}/3', ha='center', fontsize=9)
        ax.text(x[i], -1.15, f'{rec[i]} recov.', ha='center', fontsize=8, color='0.35')
    ax.set_xticks(x, labels, fontsize=9)
    ax.set_ylim(-1.4, 7.2)
    ax.axhline(0, color='0.6', lw=0.8)
    ax.set_yticks(range(0, 7))
    ax.set_ylabel('legs SUCCEEDED')
    ax.set_title('Same six alternating legs, four configurations', fontsize=11)
    ax.legend(loc='upper left', fontsize=8.5, frameon=False)

    handles = [plt.Line2D([], [], color=HALLWAY, lw=2, label='hallway-bound leg (through the hairpin)'),
               plt.Line2D([], [], color=SOUTH, lw=1.3, label='south-room leg'),
               plt.Line2D([], [], marker='x', color=FAIL, lw=0, ms=10, mew=3,
                          label='leg did not succeed (last recorded pose)')]
    fig.legend(handles=handles, loc='lower left', ncol=3, frameon=False, fontsize=9.5,
               bbox_to_anchor=(0.02, -0.01))
    fig.suptitle('Doorway navigation failure and correction — Gazebo simulation, '
                 'run-03 saved map, AMCL + Nav2', fontsize=13, fontweight='bold')
    fig.text(0.99, 0.005, 'Source: docs/test_results/validation_20261123 (doorway_trials.csv, '
             'feedback_1hz.csv). Poses: Nav2 feedback, AMCL map-frame estimates at ~1 Hz.\n'
             'DR-02 has no feedback record (wall watchdog expired before motion). '
             'Recovery totals include every leg of the series.',
             ha='right', va='bottom', fontsize=7.5, color='0.35')
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    fig.savefig(OUT, dpi=110)
    print(OUT, total, hall, rec)


if __name__ == '__main__':
    main()
