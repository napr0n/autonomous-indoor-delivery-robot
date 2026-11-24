#!/usr/bin/env python3
"""Read-only saved-map localization gate. Publishes nothing and commands no motion.

Checks, against a running saved-map stack:
  * no SLAM Toolbox node and exactly one /map publisher (map_server);
  * each observed TF edge has one parent; map->odom and odom->base_link exist;
  * AMCL map->base_link versus simulator odometry (gazebo_ros_diff_drive WORLD
    source), transformed by a supplied map->world alignment;
  * LiDAR endpoints projected through TF onto the saved map's occupied cells.

The odometry comparison is a simulator-truth comparison only when the drive
plugin reports WORLD odometry and the robot spawned at the world origin, as in
this package. It is not a physical-robot ground truth.
"""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
import yaml


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_map(path):
    meta = yaml.safe_load(path.read_text())
    pixels = np.flipud(np.asarray(Image.open(path.parent/meta['image']).convert('L')))
    occupancy = (255-pixels.astype(float))/255
    occupied = occupancy > meta['occupied_thresh']
    unknown = ~occupied & (occupancy >= meta['free_thresh'])
    # Distance (m) from each cell center to the nearest occupied cell center.
    distance = distance_transform_edt(~occupied)*meta['resolution']
    return meta, distance, unknown


class Probe(Node):
    def __init__(self):
        super().__init__('localization_probe', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.edges = {}
        self.odom = None
        self.scan = None
        tf_static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf, tf_static)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

    def on_tf(self, msg):
        for t in msg.transforms:
            self.edges.setdefault(t.child_frame_id, set()).add(t.header.frame_id)

    def on_odom(self, msg):
        self.odom = msg

    def on_scan(self, msg):
        self.scan = msg

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--map', type=Path, required=True, help='Saved map YAML loaded by map_server')
    p.add_argument('--alignment', type=float, nargs=3, default=(0., 0., 0.),
                   metavar=('X', 'Y', 'YAW'), help='map->world rigid transform (verified separately)')
    p.add_argument('--output', type=Path, help='Write the JSON report to this NEW file')
    p.add_argument('--wall-seconds', type=float, default=20.)
    p.add_argument('--max-xy-error', type=float, default=0.10)
    p.add_argument('--max-yaw-error', type=float, default=0.10)
    p.add_argument('--min-scan-match', type=float, default=0.80,
                   help='Required fraction of beams ending in observed map space that end '
                        'within --scan-tolerance of a mapped wall')
    p.add_argument('--scan-tolerance', type=float, default=0.10)
    a = p.parse_args()
    meta, distance, unknown = load_map(a.map.expanduser().resolve())
    rclpy.init(args=[])
    node = Probe()
    report = dict(map=str(a.map), alignment_map_to_world=list(a.alignment), checks={})
    try:
        deadline = time.monotonic()+a.wall_seconds
        pose = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if node.odom is None or node.scan is None:
                continue
            try:
                stamp = Time.from_msg(node.scan.header.stamp)
                map_base = node.buffer.lookup_transform('map', 'base_link', stamp)
                map_laser = node.buffer.lookup_transform('map', node.scan.header.frame_id, stamp)
                pose = (map_base, map_laser, node.scan, node.odom)
                break
            except Exception as error:
                report['last_tf_error'] = str(error)
        # Graph checks. DDS can report a participant before its node name resolves
        # ('_NODE_NAME_UNKNOWN_'); keep spinning briefly instead of failing on that race.
        settle = time.monotonic()+5
        while True:
            map_pubs = [i.node_name for i in node.get_publishers_info_by_topic('/map')]
            if '_NODE_NAME_UNKNOWN_' not in map_pubs or time.monotonic() > settle:
                break
            rclpy.spin_once(node, timeout_sec=.1)
        nodes = {('/'+ns.strip('/')+'/'+n).replace('//', '/') for n, ns in node.get_node_names_and_namespaces()}
        report['graph'] = dict(slam_nodes=sorted(n for n in nodes if 'slam' in n),
                               map_publishers=map_pubs)
        report['checks']['no_slam_node'] = not report['graph']['slam_nodes']
        report['checks']['single_map_server_publisher'] = map_pubs == ['map_server']
        multi = {c: sorted(ps) for c, ps in node.edges.items() if len(ps) > 1}
        report['tf'] = dict(edges={c: sorted(ps) for c, ps in node.edges.items()},
                            children_with_multiple_parents=multi)
        report['checks']['tf_single_parent_per_frame'] = not multi
        report['checks']['tf_chain_present'] = (node.edges.get('odom') == {'map'}
                                                and node.edges.get('base_link') == {'odom'})
        if pose is None:
            report['checks']['pose_available'] = False
        else:
            map_base, map_laser, scan, odom = pose
            report['checks']['pose_available'] = True
            est = (map_base.transform.translation.x, map_base.transform.translation.y,
                   yaw(map_base.transform.rotation))
            # Transform the AMCL estimate into the world frame using the alignment.
            ax, ay, at = a.alignment
            c, s = math.cos(at), math.sin(at)
            world_est = (c*est[0]-s*est[1]+ax, s*est[0]+c*est[1]+ay, wrap(est[2]+at))
            truth = (odom.pose.pose.position.x, odom.pose.pose.position.y, yaw(odom.pose.pose.orientation))
            dt = (Time.from_msg(scan.header.stamp).nanoseconds-Time.from_msg(odom.header.stamp).nanoseconds)*1e-9
            report['amcl_map_pose'] = dict(zip(('x', 'y', 'yaw'), est))
            report['simulator_truth_world_pose'] = dict(zip(('x', 'y', 'yaw'), truth))
            report['truth_minus_tf_stamp_s'] = -dt
            xy = math.hypot(world_est[0]-truth[0], world_est[1]-truth[1])
            yw = abs(wrap(world_est[2]-truth[2]))
            report['localization_error_vs_simulator_truth'] = dict(xy_m=xy, yaw_rad=yw)
            report['checks']['amcl_matches_simulator_truth'] = bool(xy <= a.max_xy_error and yw <= a.max_yaw_error)
            # Scan endpoints in the map frame.
            lt = map_laser.transform
            lx, ly, lyaw = lt.translation.x, lt.translation.y, yaw(lt.rotation)
            ranges = np.asarray(scan.ranges, dtype=float)
            angles = scan.angle_min+np.arange(len(ranges))*scan.angle_increment
            ok = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
            ex = lx+ranges[ok]*np.cos(lyaw+angles[ok])
            ey = ly+ranges[ok]*np.sin(lyaw+angles[ok])
            res, (ox, oy, _) = meta['resolution'], meta['origin']
            ix, iy = np.floor((ex-ox)/res).astype(int), np.floor((ey-oy)/res).astype(int)
            inside = (ix >= 0) & (iy >= 0) & (ix < distance.shape[1]) & (iy < distance.shape[0])
            d = np.full(ex.shape, np.inf)
            d[inside] = distance[iy[inside], ix[inside]]
            # Cell-center distance; add half a diagonal for the endpoint's in-cell offset.
            matched = d <= a.scan_tolerance+res/math.sqrt(2)
            # A beam ending outside the map or in an unknown cell (and not at a mapped
            # wall) says nothing about alignment: the saved map is incomplete there.
            unobserved = ~matched & ~inside
            unobserved[inside] |= ~matched[inside] & unknown[iy[inside], ix[inside]]
            judged = ~unobserved
            fraction = float(matched[judged].mean()) if judged.sum() >= 30 else 0.
            report['scan_alignment'] = dict(
                finite_beams=int(ok.sum()), beams_inside_map=int(inside.sum()),
                beams_into_unobserved_space=int(unobserved.sum()),
                matched_fraction_of_all_beams=float(matched.mean()) if len(d) else 0.,
                matched_fraction=fraction,
                median_distance_to_occupied_m=float(np.median(d[inside])) if inside.any() else None,
                tolerance_m=a.scan_tolerance,
                definition='matched_fraction excludes beams ending outside the map or in unknown '
                           'cells; at least 30 judged beams are required')
            report['checks']['scan_matches_map'] = bool(fraction >= a.min_scan_match)
        report['passed'] = all(report['checks'].values())
    finally:
        node.destroy_node()
        rclpy.shutdown()
    text = json.dumps(report, indent=2)
    if a.output:
        with a.output.open('x') as stream:
            stream.write(text+'\n')
    print(text)
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
