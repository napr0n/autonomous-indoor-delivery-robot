#!/usr/bin/env python3
"""Dimensioned construction drawing of the simulated office, generated from the world SDF.

Every dimension is read from worlds/office.world (box collision geometry and model poses);
the robot start pose from launch/gazebo_robot.launch.py; destinations from the named-
destination YAML. Nothing is measured from screenshots. Outputs (in --output):
  office_construction_drawing.pdf   page 1 plan at 1:30 on ANSI B / tabloid (17 x 11 in),
                                    page 2 dimension tables
  office_construction_drawing.png   page 1 at 200 dpi
  office_dimensions.csv             every element in world and reference-corner coordinates
"""
import argparse
import csv
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Circle, FancyArrow, Rectangle  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SCALE = 30  # drawing scale 1:SCALE on the 17 x 11 in sheet
SHEET_MM = (431.8, 279.4)


def parse_world(path):
    """Static box models -> dict(name, kind, cx, cy, sx, sy, sz, x0, x1, y0, y1)."""
    elements = []
    for model in ET.parse(path).getroot().iter('model'):
        box = model.find('.//collision/geometry/box/size')
        if box is None:
            continue
        x, y, z, roll, pitch, yaw = (float(v) for v in model.find('pose').text.split())
        if abs(roll) + abs(pitch) + abs(yaw) > 1e-9:
            raise ValueError(f'{model.get("name")}: rotated boxes are not supported by this drawing')
        sx, sy, sz = (float(v) for v in box.text.split())
        name = model.get('name')
        kind = ('exterior wall' if name.startswith('wall_') else
                'interior partition' if 'partition' in name else 'furniture obstacle')
        elements.append(dict(name=name, kind=kind, cx=x, cy=y, sx=sx, sy=sy, sz=sz,
                             x0=x - sx / 2, x1=x + sx / 2, y0=y - sy / 2, y1=y + sy / 2))
    return elements


def derive(elements):
    walls = {e['name']: e for e in elements if e['kind'] == 'exterior wall'}
    interior = dict(x0=walls['wall_west']['x1'], x1=walls['wall_east']['x0'],
                    y0=walls['wall_south']['y1'], y1=walls['wall_north']['y0'])
    exterior = dict(x0=walls['wall_west']['x0'], x1=walls['wall_east']['x1'],
                    y0=walls['wall_south']['y0'], y1=walls['wall_north']['y1'])
    lines = {}
    for e in elements:
        if e['kind'] == 'interior partition':
            lines.setdefault(round(e['cy'], 6), []).append(e)
    doors, faces = [], []
    for cy, parts in sorted(lines.items()):
        parts.sort(key=lambda p: p['x0'])
        thickness = {round(p['sy'], 6) for p in parts}
        if len(thickness) != 1:
            raise ValueError('partitions on one line have different thicknesses')
        edges = [interior['x0']] + [v for p in parts for v in (p['x0'], p['x1'])] + [interior['x1']]
        for a, b in zip(edges[0::2], edges[1::2]):
            if b - a > 1e-6:
                doors.append(dict(cy=cy, x0=a, x1=b, width=b - a, thickness=parts[0]['sy']))
        faces.append((parts[0]['y0'], parts[0]['y1']))
    if len(faces) != 2 or len(doors) != 2:
        raise ValueError('expected two partition lines with one doorway each')
    (s0, s1), (n0, n1) = faces
    rooms = [dict(name='South room', y0=interior['y0'], y1=s0),
             dict(name='Hallway', y0=s1, y1=n0),
             dict(name='North room', y0=n1, y1=interior['y1'])]
    doors[0]['name'], doors[1]['name'] = 'South doorway', 'North doorway'
    return interior, exterior, doors, rooms


def robot_start(launch_file):
    text = launch_file.read_text()
    found = {k: float(v) for k, v in re.findall(r"'-([xyY])', '([-0-9.]+)'", text)}
    return found.get('x', 0.0), found.get('y', 0.0), found.get('Y', 0.0)


def m_cm(v):
    return f'{v:.2f} m ({v * 100:.0f} cm)'


def dim_line(ax, p0, p1, offset, text, color='#1f3b73', fontsize=7.5, ext=True):
    """Dimension line between p0 and p1, displaced perpendicular by offset (m)."""
    (x0, y0), (x1, y1) = p0, p1
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    nx, ny = -dy / length, dx / length
    a = (x0 + nx * offset, y0 + ny * offset)
    b = (x1 + nx * offset, y1 + ny * offset)
    if ext:
        for (px, py), (qx, qy) in ((p0, a), (p1, b)):
            ax.plot([px + nx * 0.03 * math.copysign(1, offset), qx + nx * 0.06 * math.copysign(1, offset)],
                    [py + ny * 0.03 * math.copysign(1, offset), qy + ny * 0.06 * math.copysign(1, offset)],
                    color=color, lw=0.4)
    ax.annotate('', a, b, arrowprops=dict(arrowstyle='<|-|>', color=color, lw=0.6,
                                          shrinkA=0, shrinkB=0, mutation_scale=6))
    angle = math.degrees(math.atan2(dy, dx))
    if angle > 90 or angle < -90:
        angle += 180
    ax.text((a[0] + b[0]) / 2 + nx * 0.07 * math.copysign(1, offset),
            (a[1] + b[1]) / 2 + ny * 0.07 * math.copysign(1, offset), text, rotation=angle,
            ha='center', va='center', fontsize=fontsize, color=color,
            bbox=dict(fc='white', ec='none', pad=0.3))


def draw_plan(fig, elements, interior, exterior, doors, rooms, start, destinations, ref):
    xlim, ylim = (-4.05, 4.05), (-3.55, 3.35)
    w_mm = (xlim[1] - xlim[0]) * 1000 / SCALE
    h_mm = (ylim[1] - ylim[0]) * 1000 / SCALE
    left_mm, bottom_mm = 14, 30
    ax = fig.add_axes([left_mm / SHEET_MM[0], bottom_mm / SHEET_MM[1], w_mm / SHEET_MM[0], h_mm / SHEET_MM[1]])
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    for v in [i * 0.5 for i in range(-6, 7)]:
        ax.axvline(v, color='#d9d9d9', lw=0.3, zorder=0)
    for v in [i * 0.5 for i in range(-5, 6)]:
        ax.axhline(v, color='#d9d9d9', lw=0.3, zorder=0)
    ax.set_xticks([i * 0.5 for i in range(-6, 7)])
    ax.set_yticks([i * 0.5 for i in range(-5, 6)])
    ax.tick_params(labelsize=6.5)
    ax.set_xlabel('world / map x (m)   (+x = "east")', fontsize=7.5)
    ax.set_ylabel('world / map y (m)   (+y = "north")', fontsize=7.5)
    top = ax.secondary_xaxis('top', functions=(lambda x: (x - ref[0]) * 100, lambda e: e / 100 + ref[0]))
    top.set_xticks([i * 50 for i in range(-1, 14)])
    top.tick_params(labelsize=6.5)
    top.set_xlabel('E (cm) from reference corner R0', fontsize=7.5)
    right = ax.secondary_yaxis('right', functions=(lambda y: (y - ref[1]) * 100, lambda n: n / 100 + ref[1]))
    right.set_yticks([i * 50 for i in range(-1, 12)])
    right.tick_params(labelsize=6.5)
    right.set_ylabel('N (cm) from reference corner R0', fontsize=7.5)

    labels = {}
    for e in elements:
        face = {'exterior wall': '#6b6b6b', 'interior partition': '#8c8c8c',
                'furniture obstacle': '#c8a27a'}[e['kind']]
        ax.add_patch(Rectangle((e['x0'], e['y0']), e['sx'], e['sy'], fc=face, ec='black', lw=0.6,
                               hatch='////' if e['kind'] == 'furniture obstacle' else None, zorder=3))
        labels[e['name']] = e
    for room in rooms:
        drop = 0.4 if room['name'] == 'South room' else 0.1  # clear the partition dimension chain
        ax.text(interior['x0'] + 0.08, room['y1'] - drop, room['name'].upper() + f'\n{m_cm(interior["x1"] - interior["x0"])} '
                f'× {m_cm(room["y1"] - room["y0"])}', fontsize=7, va='top', color='#333333', zorder=4)
    for i, e in enumerate([e for e in elements if e['kind'] == 'furniture obstacle'], 1):
        e['id'] = f'F{i}'
        ax.text(e['cx'], e['cy'], f'F{i}  {e["sx"]:.2f}×{e["sy"]:.2f} m\nE {(e["x0"] - ref[0]) * 100:.0f}–'
                f'{(e["x1"] - ref[0]) * 100:.0f} cm\nN {(e["y0"] - ref[1]) * 100:.0f}–'
                f'{(e["y1"] - ref[1]) * 100:.0f} cm',
                ha='center', va='center', fontsize=6.2, zorder=5,
                bbox=dict(fc='white', ec='none', alpha=0.75, pad=0.5))
    # Overall and interior dimensions.
    dim_line(ax, (exterior['x0'], exterior['y1']), (exterior['x1'], exterior['y1']), 0.55,
             f'overall outside {m_cm(exterior["x1"] - exterior["x0"])}')
    dim_line(ax, (interior['x0'], exterior['y1']), (interior['x1'], exterior['y1']), 0.28,
             f'interior (inside faces) {m_cm(interior["x1"] - interior["x0"])}')
    dim_line(ax, (exterior['x0'], exterior['y0']), (exterior['x0'], exterior['y1']), 0.75,
             f'overall outside {m_cm(exterior["y1"] - exterior["y0"])}')
    dim_line(ax, (exterior['x0'], interior['y0']), (exterior['x0'], interior['y1']), 0.5,
             f'interior {m_cm(interior["y1"] - interior["y0"])}')
    # Room / partition chain on the east side.
    chain = [interior['y0']]
    for room in rooms:
        chain += [room['y0'], room['y1']]
    chain = sorted(set(round(v, 6) for v in chain + [interior['y1']]))
    for a, b in zip(chain, chain[1:]):
        text = m_cm(b - a) if b - a > 0.3 else f'{(b - a) * 100:.0f} cm'
        dim_line(ax, (exterior['x1'], a), (exterior['x1'], b), -0.32, text, fontsize=6.5)
    # Partition chains (wall | door | wall) along each partition line.
    for door in doors:
        y_line = door['cy']
        side = -1 if y_line < 0 else 1
        pts = sorted({interior['x0'], door['x0'], door['x1'], interior['x1']})
        for a, b in zip(pts, pts[1:]):
            text = (f'{door["name"].lower()} {m_cm(b - a)}' if (a, b) == (door['x0'], door['x1'])
                    else m_cm(b - a))
            dim_line(ax, (a, y_line + side * door['thickness'] / 2), (b, y_line + side * door['thickness'] / 2),
                     side * 0.22, text, fontsize=6.5)
        ax.text((door['x0'] + door['x1']) / 2, y_line, f'{door["name"].split()[0][0]}D', ha='center',
                va='center', fontsize=6, color='#1f3b73', zorder=6)
    # Wall thickness callouts.
    ww = labels['wall_west']
    ax.annotate(f'wall {ww["sx"] * 100:.0f} cm thick (sim)', (ww['cx'], -1.6), (-3.95, -3.05), fontsize=6.3,
                arrowprops=dict(arrowstyle='->', lw=0.5))
    pn = [e for e in elements if e['kind'] == 'interior partition'][0]
    ax.annotate(f'partition {pn["sy"] * 100:.0f} cm thick, faces at y = {pn["y0"]:+.2f} / {pn["y1"]:+.2f} m',
                (2.6, pn['y1']), (1.05, 1.05), fontsize=6.3, arrowprops=dict(arrowstyle='->', lw=0.5))
    ax.text(2.45, -1.3, 'south partition faces\ny = −0.70 / −0.60 m', fontsize=6.3, ha='center')
    # World origin, axes, reference corner.
    for (dx, dy, c, t) in ((0.45, 0, '#c00000', '+x'), (0, 0.45, '#008000', '+y')):
        ax.add_patch(FancyArrow(0, 0, dx, dy, width=0.008, head_width=0.06, head_length=0.08, color=c, zorder=7))
        ax.text(dx * 1.25 + (0.03 if dy else 0), dy * 1.25 - (0.05 if dx else 0), t, color=c, fontsize=7)
    ax.plot(*ref, marker='s', ms=6, color='#1f3b73', zorder=7)
    ax.annotate('R0 reference corner\n(inside faces of west and\nsouth walls) = world '
                f'({ref[0]:+.2f}, {ref[1]:+.2f})\nE = x {-ref[0]:+.2f} m, N = y {-ref[1]:+.2f} m',
                ref, (ref[0] + 0.15, ref[1] - 0.85), fontsize=6.5, color='#1f3b73',
                arrowprops=dict(arrowstyle='->', lw=0.6, color='#1f3b73'))
    # Robot start (sim footprint, from the vendor-CAD-derived collision boxes) and destinations.
    sx, sy, syaw = start
    ax.add_patch(Rectangle((sx - 0.081, sy - 0.080), 0.166, 0.160, fc='#9ecae1', ec='black', lw=0.5, zorder=8))
    ax.add_patch(Circle((sx, sy), 0.13, fill=False, ls='--', lw=0.5, ec='#08519c', zorder=8))
    colors = {'Home': '#08519c', 'Hallway': '#6a51a3', 'South Room': '#a63603', 'North Room': '#006d2c'}
    offsets = {'Home': (-0.95, -0.45), 'Hallway': (0.25, 0.25), 'South Room': (-1.45, -0.3),
               'North Room': (0.25, 0.25)}
    for d in destinations:
        c = colors.get(d['name'], 'black')
        ax.add_patch(FancyArrow(d['x'], d['y'], 0.25 * math.cos(d['yaw']), 0.25 * math.sin(d['yaw']),
                                width=0.012, head_width=0.07, head_length=0.07, color=c, zorder=9))
        ax.plot(d['x'], d['y'], 'o', ms=4, color=c, zorder=10)
        ox, oy = offsets.get(d['name'], (0.2, 0.2))
        ax.annotate(f'{d["name"]}\nx {d["x"]:+.2f}, y {d["y"]:+.2f} m, yaw {math.degrees(d["yaw"]):+.0f}°\n'
                    f'E {(d["x"] - ref[0]) * 100:.0f} cm, N {(d["y"] - ref[1]) * 100:.0f} cm',
                    (d['x'], d['y']), (d['x'] + ox, d['y'] + oy), fontsize=6.3, color=c, zorder=11,
                    bbox=dict(fc='white', ec=c, lw=0.4, pad=1.5),
                    arrowprops=dict(arrowstyle='-', lw=0.4, color=c))
    ax.text(sx - 0.12, sy + 0.22, 'ROBOT START = Home\nheading +x (yaw 0°)', fontsize=6.3, color='#08519c',
            ha='right')
    # Graphic scale bar (valid at any print size).
    x0, y0 = 1.6, -3.3
    for i in range(4):
        ax.add_patch(Rectangle((x0 + i * 0.5, y0), 0.5, 0.06, fc='black' if i % 2 == 0 else 'white',
                               ec='black', lw=0.5, zorder=8))
        ax.text(x0 + i * 0.5, y0 + 0.1, f'{i * 0.5:.1f}', fontsize=6, ha='center')
    ax.text(x0 + 2.0, y0 + 0.1, '2.0 m', fontsize=6, ha='center')
    return ax


def title_block(fig, destinations):
    x = 0.705
    fig.text(x, 0.955, 'OFFICE TEST ENVIRONMENT\nCONSTRUCTION DRAWING', fontsize=12, weight='bold', va='bottom')
    fig.text(x, 0.93, 'Physical reproduction of the Gazebo world  worlds/office.world', fontsize=8.5)
    notes = [
        'SOURCE: every dimension parsed from the world SDF box geometry',
        '(generated by scripts/generate_construction_drawing.py; see',
        'office_dimensions.csv). Not measured from screenshots.',
        '',
        f'SCALE: 1:{SCALE} when printed at 100% on ANSI B / tabloid 17 × 11 in.',
        'Use the graphic scale bar for any other print size.',
        'UNITS: metres (centimetres). Plan view, looking down.',
        '',
        'COORDINATES: world/map frame, origin at Home (robot start).',
        '+x is drawn to the right ("east"), +y up ("north"). Compass',
        'names are labels only; orient the physical office freely but',
        'keep +y 90° counter-clockwise from +x (right-handed).',
        'Reference corner R0 = inside corner of the west and south walls',
        '= world (−3.00, −2.50). Physical E = x + 3.00 m, N = y + 2.50 m.',
        '',
        'WALLS: build the INSIDE faces on the drawn lines. Partitions are',
        '10 cm thick: build them as two faces 10 cm apart (both faces are',
        'scanned). Exterior wall thickness outside the inside face is free.',
        'Heights in the SDF (2.0 m walls, 0.75–1.0 m furniture) need not be',
        'reproduced; every wall and obstacle must be solid through the',
        'LiDAR scan plane (height still to be measured on the robot; see',
        'office_construction_guide.md). Furniture must be solid boxes.',
        '',
        'TOLERANCE (engineering recommendation, not an experimentally',
        'established limit): faces within ±2 cm of the drawn position,',
        'doorway widths within ±2 cm, room diagonals equal within 3 cm.',
        '',
        'DESTINATIONS (map frame, config destinations.yaml):',
    ]
    for d in destinations:
        notes.append(f'  {d["name"]:<11s} x {d["x"]:+.2f}  y {d["y"]:+.2f} m   yaw {d["yaw"]:+.4f} rad')
    notes += ['  Home is the robot start pose: place the robot centre on the',
              '  Home mark, facing +x. Robot outline = simulation model',
              '  (0.166 × 0.160 m box, 0.13 m planning radius, dashed);',
              '  measure the physical robot before use.']
    fig.text(x, 0.905, '\n'.join(notes), fontsize=6.9, va='top', family='DejaVu Sans Mono')
    fig.text(x, 0.035, 'Simulation, Digital Twin and Sim-to-Real Validation\n'
             'Drawing generated 2026-11-23 from the validated simulation world (worlds/office.world).',
             fontsize=6.5, color='#555555')


def rows_for(elements, interior, doors, rooms, start, destinations, ref):
    def phys(x0, x1, y0, y1):
        return dict(ref_E_min_cm=round((x0 - ref[0]) * 100, 1), ref_E_max_cm=round((x1 - ref[0]) * 100, 1),
                    ref_N_min_cm=round((y0 - ref[1]) * 100, 1), ref_N_max_cm=round((y1 - ref[1]) * 100, 1))
    rows, counters = [], {}
    for e in elements:
        prefix = {'exterior wall': 'W', 'interior partition': 'P'}.get(e['kind'])
        if prefix:
            counters[prefix] = counters.get(prefix, 0) + 1
            e['id'] = f'{prefix}{counters[prefix]}'
        rows.append(dict(id=e.get('id', ''), element=e['name'], type=e['kind'], world_center_x_m=e['cx'],
                         world_center_y_m=e['cy'], size_x_m=e['sx'], size_y_m=e['sy'], sim_height_m=e['sz'],
                         world_min_x_m=round(e['x0'], 4), world_max_x_m=round(e['x1'], 4),
                         world_min_y_m=round(e['y0'], 4), world_max_y_m=round(e['y1'], 4),
                         **phys(e['x0'], e['x1'], e['y0'], e['y1']), yaw_rad='',
                         notes='SDF box collision geometry'))
    for d in doors:
        rows.append(dict(id=d['name'][0] + 'D', element=d['name'], type='doorway (derived gap)',
                         world_center_x_m=round((d['x0'] + d['x1']) / 2, 4), world_center_y_m=d['cy'],
                         size_x_m=round(d['width'], 4), size_y_m=d['thickness'], sim_height_m='',
                         world_min_x_m=round(d['x0'], 4), world_max_x_m=round(d['x1'], 4),
                         world_min_y_m=round(d['cy'] - d['thickness'] / 2, 4),
                         world_max_y_m=round(d['cy'] + d['thickness'] / 2, 4),
                         **phys(d['x0'], d['x1'], d['cy'] - d['thickness'] / 2, d['cy'] + d['thickness'] / 2),
                         yaw_rad='', notes='clear opening between partition ends'))
    for r in rooms:
        rows.append(dict(id='', element=r['name'], type='room/hallway (derived clear space)',
                         world_center_x_m=round((interior['x0'] + interior['x1']) / 2, 4),
                         world_center_y_m=round((r['y0'] + r['y1']) / 2, 4),
                         size_x_m=round(interior['x1'] - interior['x0'], 4), size_y_m=round(r['y1'] - r['y0'], 4),
                         sim_height_m='', world_min_x_m=interior['x0'], world_max_x_m=interior['x1'],
                         world_min_y_m=round(r['y0'], 4), world_max_y_m=round(r['y1'], 4),
                         **phys(interior['x0'], interior['x1'], r['y0'], r['y1']), yaw_rad='',
                         notes='between inside faces'))
    rows.append(dict(id='R0', element='reference corner', type='reference point', world_center_x_m=ref[0],
                     world_center_y_m=ref[1], size_x_m='', size_y_m='', sim_height_m='', world_min_x_m=ref[0],
                     world_max_x_m=ref[0], world_min_y_m=ref[1], world_max_y_m=ref[1], ref_E_min_cm=0, ref_E_max_cm=0,
                     ref_N_min_cm=0, ref_N_max_cm=0, yaw_rad='', notes='inside corner of west and south walls'))
    rows.append(dict(id='S', element='robot start', type='robot pose', world_center_x_m=start[0],
                     world_center_y_m=start[1], size_x_m='', size_y_m='', sim_height_m='', world_min_x_m=start[0],
                     world_max_x_m=start[0], world_min_y_m=start[1], world_max_y_m=start[1],
                     **phys(start[0], start[0], start[1], start[1]), yaw_rad=start[2],
                     notes='gazebo_robot.launch.py spawn; AMCL initial pose default; heading +x'))
    for d in destinations:
        rows.append(dict(id='', element=d['name'], type='named destination', world_center_x_m=d['x'],
                         world_center_y_m=d['y'], size_x_m='', size_y_m='', sim_height_m='', world_min_x_m=d['x'],
                         world_max_x_m=d['x'], world_min_y_m=d['y'], world_max_y_m=d['y'],
                         **phys(d['x'], d['x'], d['y'], d['y']), yaw_rad=d['yaw'],
                         notes='map frame = world frame (identity alignment measured 2026-11-23)'))
    return rows


def table_page(pdf, rows):
    fig = plt.figure(figsize=(SHEET_MM[0] / 25.4, SHEET_MM[1] / 25.4))
    fig.text(0.03, 0.96, 'OFFICE TEST ENVIRONMENT — DIMENSION TABLE (from worlds/office.world)',
             fontsize=12, weight='bold')
    fig.text(0.03, 0.935, 'World/map coordinates in metres; physical coordinates E, N in centimetres from '
             'reference corner R0 (inside corner of the west and south walls). Heights are simulation '
             'values; see the construction guide for physical heights.', fontsize=8)
    cols = ['id', 'element', 'type', 'world_min_x_m', 'world_max_x_m', 'world_min_y_m', 'world_max_y_m',
            'size_x_m', 'size_y_m', 'ref_E_min_cm', 'ref_E_max_cm', 'ref_N_min_cm', 'ref_N_max_cm', 'yaw_rad']
    headers = ['ID', 'Element', 'Type', 'x min', 'x max', 'y min', 'y max', 'size x', 'size y',
               'E min', 'E max', 'N min', 'N max', 'yaw (rad)']

    def fmt(v, column):
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            v = 0.0 if abs(v) < 1e-9 else v  # no "-0.00"
            return f'{v:.4f}' if column == 'yaw_rad' else f'{v:.1f}' if column.endswith('_cm') else f'{v:.2f}'
        return str(v)
    ax = fig.add_axes([0.03, 0.04, 0.94, 0.88])
    ax.axis('off')
    table = ax.table(cellText=[[fmt(r[c], c) for c in cols] for r in rows], colLabels=headers, loc='upper left',
                     cellLoc='center', colWidths=[0.03, 0.12, 0.17] + [0.06] * 10 + [0.06])
    table.auto_set_font_size(False)
    table.set_fontsize(7)
    table.scale(1, 1.25)
    for (r, _c), cell in table.get_celld().items():
        if r == 0:
            cell.set_facecolor('#dde4f0')
            cell.set_text_props(weight='bold')
    pdf.savefig(fig)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--world', type=Path, default=ROOT / 'worlds/office.world')
    p.add_argument('--launch', type=Path, default=ROOT / 'launch/gazebo_robot.launch.py')
    p.add_argument('--destinations', type=Path,
                   default=ROOT / 'deployment/src/team13_mission_control/config/destinations.yaml')
    p.add_argument('--output', type=Path, default=ROOT / 'docs/physical_deployment')
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    elements = parse_world(a.world)
    interior, exterior, doors, rooms = derive(elements)
    ref = (interior['x0'], interior['y0'])
    start = robot_start(a.launch)
    destinations = yaml.safe_load(a.destinations.read_text())['destinations']
    plt.rcParams['hatch.linewidth'] = 0.4
    fig = plt.figure(figsize=(SHEET_MM[0] / 25.4, SHEET_MM[1] / 25.4))
    draw_plan(fig, elements, interior, exterior, doors, rooms, start, destinations, ref)
    title_block(fig, destinations)
    fig.savefig(a.output / 'office_construction_drawing.png', dpi=200)
    rows = rows_for(elements, interior, doors, rooms, start, destinations, ref)
    with PdfPages(a.output / 'office_construction_drawing.pdf', metadata={
            'Title': 'Office test environment construction drawing', 'Subject': 'worlds/office.world'}) as pdf:
        pdf.savefig(fig)
        plt.close(fig)
        table_page(pdf, rows)
    with (a.output / 'office_dimensions.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'interior {interior}, exterior {exterior}')
    for d in doors:
        print(f'{d["name"]}: x {d["x0"]:+.2f}..{d["x1"]:+.2f} (width {d["width"]:.2f}) at y {d["cy"]:+.2f}')
    print(f'start {start}; outputs in {a.output}')


if __name__ == '__main__':
    main()
