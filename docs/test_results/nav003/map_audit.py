#!/usr/bin/env python3
"""Offline screening only. Treat unknown and image exterior as blocked."""
import collections
import hashlib
import math
from pathlib import Path
import yaml

root = Path(__file__).resolve().parents[3]
meta = yaml.safe_load((root / 'maps/office_navigation.yaml').read_text())
image = root / 'maps' / meta['image']
magic, size, maximum, pixels = image.read_bytes().split(b'\n', 3)
w, h = map(int, size.split())
assert magic == b'P5' and maximum == b'255' and len(pixels) == w*h
res = meta['resolution']
ox, oy, yaw = meta['origin']
assert yaw == 0 and meta['negate'] == 0 and meta['mode'] == 'trinary'
cells = [100 if (255-v)/255 > meta['occupied_thresh'] else
         0 if (255-v)/255 < meta['free_thresh'] else -1 for v in pixels]
print('PGM SHA256:', hashlib.sha256(image.read_bytes()).hexdigest())
print('width,height,resolution,origin:', w, h, res, meta['origin'])
print('occupancy counts:', dict(collections.Counter(cells)))
blocked = [(i % w, h-1-i//w) for i, v in enumerate(cells) if v != 0]

def clearance(x, y):
    # Exact point-to-closed-cell-square distance, also including image boundary.
    u, v = (x-ox)/res, (y-oy)/res
    return res * min(u, v, w-u, h-v, min(
        math.hypot(max(a-u, 0, u-a-1), max(b-v, 0, v-b-1))
        for a, b in blocked))

cfg = yaml.safe_load((root / 'config/nav2_office.yaml').read_text())
p = cfg['global_costmap']['global_costmap']['ros__parameters']
radius = p['robot_radius'] + p['footprint_padding']
# Connected cells have enough extra margin that their connecting segments also
# retain padded-footprint clearance (1/2 cell diagonal is conservative).
margin = radius + res/math.sqrt(2)
n = math.ceil(margin/res + .5)
offsets = [(da,db) for da in range(-n,n+1) for db in range(-n,n+1)
           if res*math.hypot(max(abs(da)-.5,0), max(abs(db)-.5,0)) <= margin]
def is_free(a,b):
    return 0 <= a < w and 0 <= b < h and cells[(h-1-b)*w+a] == 0
safe = {(a,b) for a in range(w) for b in range(h)
        if all(is_free(a+da,b+db) for da,db in offsets)}
start = (math.floor(-ox/res), math.floor(-oy/res))
seen = {start} if start in safe else set()
queue = collections.deque(seen)
while queue:
    a,b = queue.popleft()
    for q in [(a-1,b),(a+1,b),(a,b-1),(a,b+1)]:
        if q in safe and q not in seen:
            seen.add(q)
            queue.append(q)
for x,y in [(0,0),(1.5,0),(1.75,0),(2,0),(1.5,.25)]:
    a,b = math.floor((x-ox)/res), math.floor((y-oy)/res)
    print(f'({x:.2f},{y:.2f}): occupancy={cells[(h-1-b)*w+a]}, '
          f'point clearance={clearance(x,y):.4f} m, '
          f'padded-body margin={clearance(x,y)-radius:.4f} m, '
          f'offline connected={ (a,b) in seen }')
print('No live costmap, AMCL alignment, planner result or motion validated.')
