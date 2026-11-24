#!/usr/bin/env python3
"""Independent conservative grid screening; not a replacement for Nav2 planning.
No upstream m-explore code is copied. Coordinates are cell centers.
"""
from collections import deque
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, label, binary_dilation

CROSS = np.array([[0,1,0], [1,1,1], [0,1,0]], dtype=bool)


def resolvable_unknown(unknown, resolution, min_enclosed_area=1.0):
    """Unknown cells worth approaching (4-connected components).

    A component that does not touch the grid edge and is smaller than
    min_enclosed_area (m^2) is fully bounded by observed cells: in the office
    these are solid furniture/wall interiors and small occlusion shadows that a
    planar LiDAR cannot resolve from any reachable viewpoint. 0 disables.
    """
    if min_enclosed_area <= 0:
        return unknown
    groups, count = label(unknown, structure=CROSS)
    if not count:
        return unknown
    edge = np.zeros(unknown.shape, dtype=bool)
    edge[0,:] = edge[-1,:] = edge[:,0] = edge[:,-1] = True
    touches = np.zeros(count+1, dtype=bool)
    touches[np.unique(groups[edge & unknown])] = True
    area = np.bincount(groups.ravel(), minlength=count+1)*resolution**2
    keep = touches | (area >= min_enclosed_area)
    keep[0] = False
    return keep[groups]


def candidates(data, resolution, origin, robot, clearance=.19,
               min_frontier=.20, max_standoff=.70, min_travel=.30, goal_tolerance=.12,
               min_enclosed_unknown=1.0):
    """Return (targets, reason). Unknown, occupied, exterior block the body.

    clearance includes padded radius plus extra engineering margin. The half
    diagonal correction converts center distance into a conservative distance
    to a blocked cell square. An extra half-cell allowance protects connectors.
    """
    grid = np.asarray(data)
    if grid.ndim != 2 or resolution <= 0:
        raise ValueError('Invalid occupancy grid')
    ox, oy, angle = origin
    if abs(angle) > 1e-6:
        raise ValueError('Rotated map origin not supported; stop rather than misplace goals')
    free = (grid >= 0) & (grid <= 25)
    unknown = grid < 0
    # Padding prevents treating the map exterior as free.
    distances = distance_transform_edt(np.pad(free, 1))[1:-1,1:-1]*resolution
    safe = free & (distances > clearance + resolution/math.sqrt(2) + resolution/2)
    rx = math.floor((robot[0]-ox)/resolution)
    ry = math.floor((robot[1]-oy)/resolution)
    h,w = grid.shape
    if (not (0 <= rx < w and 0 <= ry < h) or not safe[ry,rx]
            or not point_is_clear(grid,resolution,origin,robot,clearance)):
        return recovery_candidates(grid, resolution, origin, robot, clearance), 'robot_not_in_cleared_free_cell'
    # Four-connectivity avoids diagonal corner cutting.
    reach = np.zeros(grid.shape, dtype=bool)
    steps = np.full(grid.shape, -1, dtype=int)
    reach[ry,rx], steps[ry,rx] = True, 0
    queue = deque([(ry,rx)])
    while queue:
        y,x = queue.popleft()
        for ny,nx in [(y-1,x),(y+1,x),(y,x-1),(y,x+1)]:
            if 0 <= ny < h and 0 <= nx < w and safe[ny,nx] and not reach[ny,nx]:
                reach[ny,nx], steps[ny,nx] = True, steps[y,x]+1
                queue.append((ny,nx))
    # Frontiers border unknown space that observation can still resolve.
    frontier = free & binary_dilation(resolvable_unknown(unknown, resolution, min_enclosed_unknown),
                                      structure=CROSS)
    groups, count = label(frontier, structure=np.ones((3,3)))
    result = []
    for group in range(1,count+1):
        region = groups == group
        size = int(region.sum())
        if size*resolution < min_frontier:
            continue
        dist, nearest = distance_transform_edt(~region, return_indices=True)
        # Reserve the configured Nav2 XY acceptance tolerance at viewpoints.
        # Connectivity still uses the original clearance, so doors are not narrowed.
        endpoint_safe = distances > clearance + goal_tolerance + resolution/math.sqrt(2)
        eligible = reach & endpoint_safe & (dist*resolution <= max_standoff) & (steps*resolution >= min_travel)
        ys,xs = np.nonzero(eligible)
        if not len(xs):
            continue
        # Favor approach to frontier while limiting travel; no unknown-cell centroid goal.
        costs = dist[ys,xs]*2 + steps[ys,xs]*.25
        # Retain separated alternatives on one long boundary. If one viewpoint
        # is blacklisted, it must not hide the rest of that frontier component.
        chosen = []
        for i in np.argsort(costs):
            y,x = int(ys[i]),int(xs[i])
            if any(math.hypot(x-cx,y-cy)*resolution < .40 for cy,cx in chosen):
                continue
            chosen.append((y,x))
            fy,fx = int(nearest[0,y,x]),int(nearest[1,y,x])
            result.append(dict(x=ox+(x+.5)*resolution, y=oy+(y+.5)*resolution,
                               yaw=math.atan2(fy-y,fx-x), frontier_cells=size,
                               grid_distance_m=float(steps[y,x]*resolution),
                               clearance_lower_bound_m=float(distances[y,x]-resolution/math.sqrt(2)),
                               score=float(costs[i]*resolution)))
            if len(chosen) >= 8:
                break
    result.sort(key=lambda c:c['score'])
    return result, 'candidates' if result else 'no_cleared_frontier_targets'


def map_counts(data, resolution):
    a = np.asarray(data)
    free = int(((a >= 0) & (a <= 25)).sum())
    occupied = int((a >= 65).sum())
    unknown = int((a < 0).sum())
    intermediate = int(a.size-free-occupied-unknown)
    return dict(free=free, occupied=occupied, unknown=unknown, intermediate=intermediate,
                observed_area_m2=(a.size-unknown)*resolution**2)


def point_is_clear(data, resolution, origin, point, clearance=.19):
    """Check actual world point against closed blocked cell squares and exterior."""
    ox,oy,angle = origin
    if abs(angle) > 1e-6 or resolution <= 0:
        return False
    a = np.asarray(data)
    h,w = a.shape
    u,v = (point[0]-ox)/resolution,(point[1]-oy)/resolution
    if min(u,v,w-u,h-v)*resolution <= clearance:
        return False
    n = math.ceil(clearance/resolution)+1
    cx,cy = math.floor(u),math.floor(v)
    for y in range(max(0,cy-n),min(h,cy+n+1)):
        for x in range(max(0,cx-n),min(w,cx+n+1)):
            if not 0 <= a[y,x] <= 25:
                d = resolution*math.hypot(max(x-u,0,u-x-1),max(y-v,0,v-y-1))
                if d <= clearance:
                    return False
    return True


def path_is_clear(data, resolution, origin, points, clearance=.19):
    """Certify entire segments, not just waypoints (distance is 1-Lipschitz)."""
    if not points:
        return False
    if len(points) == 1:
        return point_is_clear(data, resolution, origin, points[0], clearance)
    for a, b in zip(points, points[1:]):
        length = math.hypot(b[0]-a[0], b[1]-a[1])
        n = max(1, math.ceil(length/(resolution/4)))
        for i in range(n+1):
            t = i/n
            point = (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
            if not point_is_clear(data, resolution, origin, point, clearance+length/n/2):
                return False
    return True


def recovery_candidates(data, resolution, origin, robot, clearance=.19):
    """Bridge raster conservatism only; never relax the requested body clearance.

    Unknown and occupied starts remain blocked. Nav2 must additionally plan and
    execute the connector using its live costmaps. No open-loop reverse motion.
    """
    if not point_is_clear(data, resolution, origin, robot, clearance):
        return []
    free = (data >= 0) & (data <= 25)
    d = distance_transform_edt(np.pad(free, 1))[1:-1,1:-1]*resolution
    ys, xs = np.nonzero(d > clearance+resolution/math.sqrt(2)+resolution/2)
    options = []
    for y, x in zip(ys, xs):
        point = (origin[0]+(x+.5)*resolution, origin[1]+(y+.5)*resolution)
        travel = math.hypot(point[0]-robot[0], point[1]-robot[1])
        if .15 <= travel <= .75:
            options.append((travel, point))
    result = []
    for travel, point in sorted(options):
        if any(math.hypot(point[0]-c['x'],point[1]-c['y']) < .20 for c in result):
            continue
        if path_is_clear(data,resolution,origin,[robot,point],clearance):
            result.append(dict(x=point[0],y=point[1],yaw=robot[2] if len(robot)>2 else 0.,
                               score=travel,recovery=True))
        if len(result) == 8:
            break
    return result
