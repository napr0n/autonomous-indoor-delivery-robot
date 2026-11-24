#!/usr/bin/env python3
"""Offline Humble compatibility and first-goal map checks; no ROS graph required."""
from collections import Counter, deque
import argparse
import ctypes
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--share', type=Path, help='Package source or installed share directory')
    share = args.parse_args().share or Path(get_package_share_directory('team13_simulation'))
    config = yaml.safe_load((share / 'config/nav2_office.yaml').read_text())
    # Use ROS's own C parser as well as a generic YAML parser: parameter files
    # have additional constraints on scalar/array types and node structure.
    class Allocator(ctypes.Structure):
        _fields_ = [(name, ctypes.c_void_p) for name in
                    ['allocate', 'deallocate', 'reallocate', 'zero_allocate', 'state']]
    prefix = Path(get_package_prefix('rcl_yaml_param_parser'))
    rcutils = ctypes.CDLL(str(prefix / 'lib/librcutils.so'))
    rcutils.rcutils_get_default_allocator.restype = Allocator
    parser = ctypes.CDLL(str(prefix / 'lib/librcl_yaml_param_parser.so'))
    parser.rcl_yaml_node_struct_init.argtypes = [Allocator]
    parser.rcl_yaml_node_struct_init.restype = ctypes.c_void_p
    parser.rcl_parse_yaml_file.argtypes = [ctypes.c_char_p, ctypes.c_void_p]
    parser.rcl_parse_yaml_file.restype = ctypes.c_bool
    parser.rcl_yaml_node_struct_fini.argtypes = [ctypes.c_void_p]
    params = parser.rcl_yaml_node_struct_init(rcutils.rcutils_get_default_allocator())
    require(params, 'Could not allocate ROS YAML parser')
    try:
        require(parser.rcl_parse_yaml_file(str(share / 'config/nav2_office.yaml').encode(), params),
                'ROS C parameter parser rejected navigation configuration')
    finally:
        parser.rcl_yaml_node_struct_fini(params)
    print('PASS: ROS C parameter parser')

    specs = [
        ('nav2_amcl', 'plugins.xml', config['amcl']['ros__parameters']['robot_model_type']),
        ('dwb_core', 'local_planner_plugin.xml', config['controller_server']['ros__parameters']['FollowPath']['plugin']),
        ('nav2_navfn_planner', 'global_planner_plugin.xml', config['planner_server']['ros__parameters']['GridBased']['plugin']),
    ]
    for key in ['progress_checker', 'general_goal_checker']:
        specs.append(('nav2_controller', 'plugins.xml', config['controller_server']['ros__parameters'][key]['plugin']))
    for key in ['spin', 'backup', 'wait']:
        specs.append(('nav2_behaviors', 'behavior_plugin.xml', config['behavior_server']['ros__parameters'][key]['plugin']))
    for node in ['global_costmap', 'local_costmap']:
        params = config[node][node]['ros__parameters']
        require(params['use_sim_time'] and params['robot_base_frame'] == 'base_link', node)
        for layer in params['plugins']:
            specs.append(('nav2_costmap_2d', 'costmap_plugins.xml', params[layer]['plugin']))
    for package, filename, name in specs:
        registry = ET.parse(Path(get_package_share_directory(package)) / filename)
        entries = registry.findall('.//class')
        require(any(name in (c.get('name'), c.get('type')) for c in entries),
                f'Plugin not exported by installed Humble: {name}')
    for lib in config['bt_navigator']['ros__parameters']['plugin_lib_names']:
        require((Path(get_package_prefix('nav2_bt_navigator')) / 'lib' / f'lib{lib}.so').is_file(),
                f'BT shared library missing: {lib}')
    print('PASS: configured plugins exported by installed Humble; BT libraries present')

    meta = yaml.safe_load((share / 'maps/office_navigation.yaml').read_text())
    # This checked-in image is a simple binary PGM with no comment lines.
    magic, dimensions, maximum, pixels = (share / 'maps' / meta['image']).read_bytes().split(b'\n', 3)
    width, height = map(int, dimensions.split())
    require(magic == b'P5' and maximum == b'255' and len(pixels) == width * height, 'PGM structure')
    require((width, height) == (120, 86), 'Unexpected office map dimensions')
    classify = lambda shade: 100 if (255-shade)/255 > meta['occupied_thresh'] else (0 if (255-shade)/255 < meta['free_thresh'] else -1)
    cells = [classify(v) for v in pixels]
    counts = Counter(cells)
    require(counts == Counter({-1: 6518, 0: 3572, 100: 230}), f'Unexpected map classification: {counts}')
    print(f'PASS: navigation map occupied/free/unknown counts: {dict(counts)}')

    res = meta['resolution']
    ox, oy, yaw = meta['origin']
    require(yaw == 0, 'This check expects an axis-aligned map')
    def index(x, y):
        return math.floor((x-ox)/res), height-1-math.floor((y-oy)/res)
    radius = config['global_costmap']['global_costmap']['ros__parameters']['robot_radius'] + config['global_costmap']['global_costmap']['ros__parameters']['footprint_padding']
    # Treat unknown as blocked and include half a cell diagonal for raster error.
    margin = radius + res / math.sqrt(2)
    n = math.ceil(margin/res)
    offsets = [(dx, dy) for dx in range(-n,n+1) for dy in range(-n,n+1)
               if math.hypot(dx*res, dy*res) <= margin]
    safe = set()
    for y in range(height):
        for x in range(width):
            if all(0 <= x+dx < width and 0 <= y+dy < height and
                   cells[(y+dy)*width+x+dx] == 0 for dx,dy in offsets):
                safe.add((x,y))
    start, goal = index(0,0), index(0.75,0)
    require(start in safe and goal in safe, 'Initial pose or first goal lacks footprint clearance')
    seen = {start}; queue = deque([start])
    while queue:
        x,y = queue.popleft()
        for p in [(x+1,y),(x-1,y),(x,y+1),(x,y-1)]:
            if p in safe and p not in seen:
                seen.add(p); queue.append(p)
    require(goal in seen, 'First goal disconnected in footprint-inflated known-free map')
    print('PASS: (0,0) to (0.75,0) connected in known-free grid with footprint clearance')
    print('STATIC CHECK ONLY: no AMCL alignment, Nav2 path or robot motion verified.')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'FAIL: {exc}', file=sys.stderr)
        sys.exit(1)
