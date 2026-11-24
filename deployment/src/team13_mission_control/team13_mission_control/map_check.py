"""Offline checks of named destinations against a saved occupancy map (no ROS graph needed).

For every destination: inside the map, on a known-free cell, at least the configured clearance
from any occupied/unknown cell or the map edge, and connected to Home through cells whose
clearance exceeds the robot radius (circular-footprint approximation). This is a static
feasibility check; Nav2 planning and motion are verified separately.
"""
from collections import deque
import hashlib
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml


def load_map(map_yaml):
    map_yaml = Path(map_yaml)
    meta = yaml.safe_load(map_yaml.read_text())
    image = map_yaml.parent / meta['image']
    if meta.get('origin', [0, 0, 0])[2] != 0:
        raise ValueError('Only axis-aligned maps (origin yaw 0) are supported')
    pixels = np.flipud(np.asarray(Image.open(image).convert('L')))
    occupancy = (255 - pixels.astype(float)) / 255
    if meta.get('negate', 0):
        occupancy = 1 - occupancy
    free = occupancy < meta['free_thresh']
    occupied = occupancy > meta['occupied_thresh']
    return dict(free=free, occupied=occupied, resolution=float(meta['resolution']),
                origin=tuple(float(v) for v in meta['origin'][:2]),
                sha256=hashlib.sha256(image.read_bytes()).hexdigest(), image=str(image))


def clearance_grid(grid):
    """Metres from each cell centre to the nearest non-free cell, treating the map edge as blocked."""
    padded = np.pad(grid['free'], 1, constant_values=False)
    return distance_transform_edt(padded)[1:-1, 1:-1] * grid['resolution']


def cell(grid, x, y):
    ox, oy = grid['origin']
    return (math.floor((y - oy) / grid['resolution']), math.floor((x - ox) / grid['resolution']))


def check(destinations, map_yaml, robot_radius=0.14):
    """Return (all_ok, rows). robot_radius should include footprint padding."""
    grid = load_map(map_yaml)
    clear = clearance_grid(grid)
    rows_n, cols_n = grid['free'].shape
    passable = clear > robot_radius
    home = destinations.home_destination()
    reach = np.zeros_like(passable)
    hi, hj = cell(grid, home.x, home.y)
    if 0 <= hi < rows_n and 0 <= hj < cols_n and passable[hi, hj]:
        reach[hi, hj] = True
        queue = deque([(hi, hj)])
        while queue:
            i, j = queue.popleft()
            for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < rows_n and 0 <= b < cols_n and passable[a, b] and not reach[a, b]:
                    reach[a, b] = True
                    queue.append((a, b))
    rows, ok_all = [], True
    sha_ok = (not destinations.map_image_sha256) or destinations.map_image_sha256 == grid['sha256']
    for d in destinations.destinations.values():
        i, j = cell(grid, d.x, d.y)
        inside = 0 <= i < rows_n and 0 <= j < cols_n
        row = dict(name=d.name, x=d.x, y=d.y, yaw=d.yaw, inside_map=inside,
                   known_free=bool(inside and grid['free'][i, j]),
                   clearance_m=round(float(clear[i, j]), 3) if inside else None,
                   reachable_from_home=bool(inside and reach[i, j]))
        row['clearance_ok'] = bool(inside and clear[i, j] >= max(destinations.min_goal_clearance_m,
                                                               robot_radius))
        row['ok'] = all((row['inside_map'], row['known_free'], row['clearance_ok'],
                         row['reachable_from_home']))
        ok_all &= row['ok']
        rows.append(row)
    return ok_all and sha_ok, dict(map_image=grid['image'], map_sha256=grid['sha256'],
                                   map_sha256_matches_config=sha_ok, robot_radius_m=robot_radius,
                                   min_goal_clearance_m=destinations.min_goal_clearance_m,
                                   destinations=rows,
                                   limitation='Static map check: circular footprint, no Nav2 '
                                              'planning, no dynamic obstacles, no motion.')
