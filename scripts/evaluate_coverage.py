#!/usr/bin/env python3
"""Offline reachable robot-center baseline from this office's SDF box collisions.
Requires a supplied map->world alignment; identity is an assumption, not survey.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label
import yaml
from save_exploration_map import audit


def evaluate(world, map_yaml, alignment=(0.,0.,0.), resolution=.05):
    boxes = []
    for model in ET.parse(world).findall('.//world/model'):
        if model.get('name') == 'ground_plane':
            continue
        pose = list(map(float, model.findtext('pose', '0 0 0 0 0 0').split()))
        if any(abs(v)>1e-8 for v in pose[3:]):
            raise ValueError('Baseline supports only axis-aligned office boxes')
        for link in model.findall('link'):
            if link.find('pose') is not None:
                raise ValueError('Unsupported link pose')
            for collision in link.findall('collision'):
                if collision.find('pose') is not None:
                    raise ValueError('Unsupported collision pose')
                size = collision.findtext('geometry/box/size')
                if size is None:
                    raise ValueError('Unsupported collision shape')
                sx,sy,sz = map(float,size.split())
                boxes.append((pose[0],pose[1],sx,sy))
    # Interior bounds derived from named outer wall collision faces.
    root = ET.parse(world)
    def wall(name):
        m = root.find(f'.//model[@name="{name}"]')
        xyz = list(map(float,m.findtext('pose').split()))
        size = list(map(float,m.findtext('.//collision/geometry/box/size').split()))
        return xyz,size
    west,ws=wall('wall_west'); east,es=wall('wall_east')
    south,ss=wall('wall_south'); north,ns=wall('wall_north')
    xmin,xmax=west[0]+ws[0]/2,east[0]-es[0]/2
    ymin,ymax=south[1]+ss[1]/2,north[1]-ns[1]/2
    xx,yy=np.meshgrid(np.arange(xmin+resolution/2,xmax,resolution),
                      np.arange(ymin+resolution/2,ymax,resolution))
    blocked=np.zeros(xx.shape,bool)
    for x,y,sx,sy in boxes:
        blocked |= (abs(xx-x)<=sx/2+resolution/2)&(abs(yy-y)<=sy/2+resolution/2)
    safe=(distance_transform_edt(np.pad(~blocked,1))[1:-1,1:-1]*resolution > .14+resolution/math.sqrt(2))
    groups,_=label(safe)
    spawn=(int((0-ymin)/resolution),int((0-xmin)/resolution))
    group=groups[spawn]
    if not group:
        raise ValueError('Spawn is blocked in baseline')
    reachable=groups==group
    meta=yaml.safe_load(map_yaml.read_text())
    audit(map_yaml)
    pixels=np.flipud(np.asarray(Image.open(map_yaml.parent/meta['image']).convert('L')))
    occ=(255-pixels.astype(float))/255
    values=np.where(occ>meta['occupied_thresh'],100,np.where(occ<meta['free_thresh'],0,-1))
    # world = R(alignment yaw) * map + alignment translation.
    dx,dy=xx-alignment[0],yy-alignment[1]
    c,s=math.cos(alignment[2]),math.sin(alignment[2])
    mx,my=c*dx+s*dy,-s*dx+c*dy
    ox,oy,angle=meta['origin']; c,s=math.cos(angle),math.sin(angle)
    ix=np.floor((c*(mx-ox)+s*(my-oy))/meta['resolution']).astype(int)
    iy=np.floor((-s*(mx-ox)+c*(my-oy))/meta['resolution']).astype(int)
    inside=(ix>=0)&(iy>=0)&(ix<values.shape[1])&(iy<values.shape[0])
    sampled=np.full(xx.shape,-1)
    sampled[inside]=values[iy[inside],ix[inside]]
    total=int(reachable.sum())
    counts={name:int((reachable&(sampled==v)).sum()) for name,v in [('free',0),('occupied',100),('unknown',-1)]}
    return dict(map=audit(map_yaml),alignment_map_to_world=list(alignment),baseline_resolution_m=resolution,
        baseline='Spawn-connected robot centers, padded radius 0.14 m, conservative rasterized SDF boxes',
        reachable_area_m2=total*resolution**2,
        reachable_class_area_m2={k:v*resolution**2 for k,v in counts.items()},
        reachable_observed_fraction=(counts['free']+counts['occupied'])/total,
        reachable_free_fraction=counts['free']/total,
        limitation='Conditional on alignment; occupied-on-reachable cells indicate mismatch. Not total floor or visibility coverage.')


def fit_alignment(world, map_yaml, span=.15, step=.01, yaw_span=math.radians(3),
                  yaw_step=math.radians(.25), resolution=.01):
    """Rigid map->world fit of saved occupied cells to SDF collision boxes.

    Minimizes the mean distance from each occupied cell center to the nearest
    SDF box (grid search). Evidence for alignment, not an independent survey:
    it assumes the walls/furniture in the SDF are where Gazebo simulated them.
    """
    boxes = []
    for model in ET.parse(world).findall('.//world/model'):
        if model.get('name') == 'ground_plane':
            continue
        pose = list(map(float, model.findtext('pose', '0 0 0 0 0 0').split()))
        for size in model.findall('link/collision/geometry/box/size'):
            sx, sy, _ = map(float, size.text.split())
            boxes.append((pose[0], pose[1], sx, sy))
    xs = np.arange(-6, 6, resolution); ys = np.arange(-6, 6, resolution)
    X, Y = np.meshgrid(xs, ys)
    solid = np.zeros(X.shape, bool)
    for x, y, sx, sy in boxes:
        solid |= (abs(X-x) <= sx/2) & (abs(Y-y) <= sy/2)
    distance = distance_transform_edt(~solid)*resolution
    meta = yaml.safe_load(map_yaml.read_text())
    pixels = np.flipud(np.asarray(Image.open(map_yaml.parent/meta['image']).convert('L')))
    iy, ix = np.nonzero((255-pixels.astype(float))/255 > meta['occupied_thresh'])
    ox, oy, angle = meta['origin']
    if abs(angle) > 1e-9:
        raise ValueError('Rotated map origin unsupported')
    mx, my = ox+(ix+.5)*meta['resolution'], oy+(iy+.5)*meta['resolution']

    def score(dx, dy, dt):
        c, s = math.cos(dt), math.sin(dt)
        wx, wy = c*mx-s*my+dx, s*mx+c*my+dy
        j = np.clip(((wx-xs[0])/resolution).astype(int), 0, len(xs)-1)
        i = np.clip(((wy-ys[0])/resolution).astype(int), 0, len(ys)-1)
        return distance[i, j]
    best = min((float(score(dx, dy, dt).mean()), dx, dy, dt)
               for dx in np.arange(-span, span+1e-9, step)
               for dy in np.arange(-span, span+1e-9, step)
               for dt in np.arange(-yaw_span, yaw_span+1e-9, yaw_step))
    identity, fitted = score(0, 0, 0), score(*best[1:])
    summary = lambda d: dict(mean_m=float(d.mean()), median_m=float(np.median(d)),
                             within_one_map_cell=float((d <= meta['resolution']).mean()))
    cell = meta['resolution']
    # Identity is accepted when the best rigid fit is within one cell / 1 degree of
    # identity and identity itself fits well. 100% within one cell is not required:
    # cell-center quantization leaves a few boundary cells just beyond 0.05 m.
    criteria = dict(best_fit_offset_max_m=cell, best_fit_yaw_max_rad=math.radians(1),
                    identity_mean_max_m=cell/2, identity_within_one_cell_min=.95)
    supported = bool(math.hypot(best[1], best[2]) <= criteria['best_fit_offset_max_m']+1e-9
                     and abs(best[3]) <= criteria['best_fit_yaw_max_rad']
                     and identity.mean() <= criteria['identity_mean_max_m']
                     and (identity <= cell).mean() >= criteria['identity_within_one_cell_min'])
    return dict(occupied_cells=int(len(mx)), identity_supported=supported,
                identity_criteria=criteria, identity=summary(identity),
                best_fit=dict(x=float(best[1]), y=float(best[2]), yaw=float(best[3]), **summary(fitted)),
                search=dict(translation_span_m=span, translation_step_m=step,
                            yaw_span_rad=yaw_span, yaw_step_rad=yaw_step),
                limitation='Fit to SDF geometry; translation is quantized to the search step.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--world',type=Path,required=True)
    p.add_argument('--map',type=Path,required=True)
    mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--alignment',type=float,nargs=3,metavar=('X','Y','YAW'))
    mode.add_argument('--fit-alignment',action='store_true',
                      help='Report the fitted alignment, then evaluate using identity '
                           'if the fit supports it (see identity_criteria in the output).')
    a=p.parse_args()
    if a.fit_alignment:
        fit=fit_alignment(a.world,a.map)
        if not fit['identity_supported']:
            raise SystemExit(json.dumps(dict(alignment_fit=fit,error='Identity alignment not supported; '
                                             'pass --alignment explicitly after inspection'),indent=2))
        report=evaluate(a.world,a.map,(0.,0.,0.))
        report['alignment_fit']=fit
        print(json.dumps(report,indent=2))
        return
    print(json.dumps(evaluate(a.world,a.map,a.alignment),indent=2))

if __name__=='__main__':
    main()
