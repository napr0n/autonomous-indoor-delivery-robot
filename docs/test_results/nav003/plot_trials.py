#!/usr/bin/env python3
"""Plot real navigation summaries only; retain failures in the input/report."""
import argparse
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('summaries', type=Path, nargs='+')
p.add_argument('--out', type=Path, required=True)
a = p.parse_args()
rows = []
for path in a.summaries:
    with path.open() as f:
        rows.extend(csv.DictReader(f))
rows = [r for r in rows if r['mode'] == 'navigation']
if not rows:
    p.error('No navigation records; no plot generated')
fig, axes = plt.subplots(1, 2, figsize=(10,4))
for ax, field, label, limit in zip(axes, ['xy_error_m','yaw_error_rad'],
        ['Estimated XY error (m)', 'Estimated yaw error (rad)'], [.12,.20]):
    for i,r in enumerate(rows):
        if r[field]:
            ax.scatter(i,float(r[field]), color='tab:blue' if r['navigation_status']=='4' else 'tab:red')
    ax.axhline(limit, color='black', linestyle='--', label='Configured tolerance')
    ax.set_xticks(range(len(rows)), [r['trial'] for r in rows], rotation=45, ha='right')
    ax.set_ylabel(label)
    ax.grid(alpha=.25)
    ax.legend()
fig.suptitle('NAV-003: blue = action succeeded; red = other result; missing poses omitted')
fig.tight_layout()
if a.out.exists():
    p.error('Output already exists; choose a new filename')
fig.savefig(a.out, dpi=160)
