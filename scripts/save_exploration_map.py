#!/usr/bin/env python3
"""Save current /map into a NEW directory and audit its actual trinary cells.
Stop exploration and verify robot stopped before invoking this script.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
from PIL import Image
import yaml


def audit(path):
    meta = yaml.safe_load(path.read_text())
    assert meta['mode'] == 'trinary' and meta['negate'] == 0
    assert meta['resolution'] > 0 and len(meta['origin']) == 3
    image_path = path.parent/meta['image']
    pixels = np.asarray(Image.open(image_path).convert('L'))
    occupancy = (255-pixels.astype(float))/255
    occupied = occupancy > meta['occupied_thresh']
    free = (~occupied) & (occupancy < meta['free_thresh'])
    unknown = ~(free|occupied)
    # Saver's standard trinary unknown gray MUST remain unknown on reload.
    gray205 = (255-205)/255
    if gray205 < meta['free_thresh'] or gray205 > meta['occupied_thresh']:
        raise RuntimeError('Unsafe YAML thresholds: gray 205 would not remain unknown')
    return dict(yaml=str(path.resolve()),image=str(image_path.resolve()),
                resolution_m=meta['resolution'],origin=meta['origin'],
                width=pixels.shape[1],height=pixels.shape[0],
                occupied=int(occupied.sum()),free=int(free.sum()),unknown=int(unknown.sum()),
                observed_area_m2=int((free|occupied).sum())*meta['resolution']**2,
                free_area_m2=int(free.sum())*meta['resolution']**2,
                occupied_area_m2=int(occupied.sum())*meta['resolution']**2,
                unknown_area_m2=int(unknown.sum())*meta['resolution']**2,
                sha256=hashlib.sha256(image_path.read_bytes()).hexdigest(),
                limitation='Map-cell statistics do not establish full office coverage.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument('--output',type=Path,help='NEW map directory to create')
    group.add_argument('--audit',type=Path,help='Existing YAML: read-only audit')
    args = p.parse_args()
    if args.audit:
        print(json.dumps(audit(args.audit),indent=2))
        return
    directory = args.output.expanduser().resolve()
    directory.mkdir(parents=True,exist_ok=False)
    # 0.196 (not 0.25) prevents standard unknown gray 205 becoming free on reload.
    command = ['ros2','run','nav2_map_server','map_saver_cli','-t','/map',
               '-f',str(directory/'office_explored'),'--fmt','pgm','--mode','trinary',
               '--free','0.196','--occ','0.65','--ros-args','-p','use_sim_time:=true',
               '-p','save_map_timeout:=10.0','-p','map_subscribe_transient_local:=true']
    (directory/'save_command.json').write_text(json.dumps(command,indent=2)+'\n')
    with (directory/'save.log').open('x') as log:
        subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=60)
    report = audit(directory/'office_explored.yaml')
    (directory/'map_audit.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
