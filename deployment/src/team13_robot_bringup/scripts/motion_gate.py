#!/usr/bin/env python3
"""Motion-authorization gate between Nav2 and the robot's /cmd_vel (hardware only).

    velocity_smoother -> /cmd_vel_nav_smoothed -> [motion_gate] -> /cmd_vel -> micro-ROS board

Default state: NOT AUTHORIZED; Nav2 velocity commands are replaced by zero. Motion requires
two independent decisions:
  1. launch argument allow_motion:=true (commissioning checklist complete), and
  2. a runtime request:  ros2 service call /team13/motion_gate/authorize std_srvs/srv/SetBool "{data: true}"
     accepted only while every readiness check passes.

While authorized, the gate forwards commands clamped to conservative limits (no reverse by
default). It latches a fault and publishes zero velocity when LiDAR, odometry, localization,
the operator heartbeat or the command stream goes stale; re-authorization is then required.

THIS IS A SOFTWARE INTERLOCK, NOT AN EMERGENCY STOP. It cannot stop the robot if this
process, the Raspberry Pi, the micro-ROS agent or the motor board fails, or if the board
keeps executing its last command. An independent, verified physical emergency stop is a
deployment prerequisite.
"""
import json
import math


class GateLogic:
    """ROS-free decision logic; all times are seconds on one monotonic clock."""

    def __init__(self, allow_motion=False, require_heartbeat=True, require_localization=True,
                 scan_timeout=0.5, odom_timeout=0.5, heartbeat_timeout=1.0, localization_timeout=1.0,
                 cmd_timeout=0.5, max_linear=0.10, max_angular=0.40, allow_reverse=False, stop_burst_s=1.0):
        self.allow_motion = allow_motion
        self.require_heartbeat = require_heartbeat
        self.require_localization = require_localization
        self.timeouts = dict(scan=scan_timeout, odom=odom_timeout, heartbeat=heartbeat_timeout,
                             localization=localization_timeout)
        self.cmd_timeout = cmd_timeout
        self.max_linear, self.max_angular, self.allow_reverse = max_linear, max_angular, allow_reverse
        self.stop_burst_s = stop_burst_s
        self.last = dict(scan=None, odom=None, heartbeat=None, localization=None, cmd=None)
        self.cmd = (0.0, 0.0)
        self.authorized = False
        self.fault = None
        self.stop_until = -math.inf
        self.sent_nonzero = False

    def stamp(self, source, now, cmd=None):
        self.last[source] = now
        if cmd is not None:
            self.cmd = cmd

    def checks(self, now):
        required = ['scan', 'odom'] + (['heartbeat'] if self.require_heartbeat else []) + \
                   (['localization'] if self.require_localization else [])
        result = {}
        for name in required:
            t = self.last[name]
            result[name] = t is not None and now - t <= self.timeouts[name]
        return result

    def reason(self, now):
        if not self.allow_motion:
            return 'allow_motion is false (commissioning not complete)'
        failed = [k for k, ok in self.checks(now).items() if not ok]
        if failed:
            return 'stale or missing: ' + ', '.join(failed)
        if self.fault:
            return f'latched fault: {self.fault}; re-authorize'
        if not self.authorized:
            return 'not authorized (call /team13/motion_gate/authorize)'
        return 'motion permitted'

    def request(self, authorize, now):
        """Service handler. Returns (accepted, message)."""
        if not authorize:
            self.authorized = False
            self.stop_until = now + self.stop_burst_s
            return True, 'deauthorized; publishing zero velocity'
        if not self.allow_motion:
            return False, 'refused: allow_motion is false (commissioning not complete)'
        failed = [k for k, ok in self.checks(now).items() if not ok]
        if failed:
            return False, 'refused: stale or missing ' + ', '.join(failed)
        self.authorized, self.fault = True, None
        return True, 'authorized: Nav2 commands forwarded within limits'

    def clamp(self, v, w):
        low = -self.max_linear if self.allow_reverse else 0.0
        return min(max(v, low), self.max_linear), min(max(w, -self.max_angular), self.max_angular)

    def step(self, now):
        """Return the Twist (v, w) to publish now, or None to publish nothing."""
        ready = all(self.checks(now).values())
        if self.authorized and not ready:
            self.authorized = False
            self.fault = 'stale ' + ', '.join(k for k, ok in self.checks(now).items() if not ok)
            self.stop_until = now + self.stop_burst_s
        cmd_fresh = self.last['cmd'] is not None and now - self.last['cmd'] <= self.cmd_timeout
        if self.authorized and ready and self.allow_motion:
            if cmd_fresh:
                out = self.clamp(*self.cmd)
                self.sent_nonzero = out != (0.0, 0.0)
                return out
            if self.sent_nonzero:  # command stream stopped: stop the robot once
                self.sent_nonzero = False
                self.stop_until = now + self.stop_burst_s
            return (0.0, 0.0) if now < self.stop_until else None
        # Not permitted: block Nav2. Zero while Nav2 is commanding and during the stop burst.
        self.sent_nonzero = False
        if now < self.stop_until or cmd_fresh:
            return 0.0, 0.0
        return None

    def status(self, now):
        ages = {k: (round(now - t, 3) if t is not None else None) for k, t in self.last.items()}
        return dict(motion_permitted=self.authorized and self.allow_motion and all(self.checks(now).values())
                    and self.fault is None,
                    authorized=self.authorized, allow_motion=self.allow_motion, checks=self.checks(now),
                    ages_s=ages, fault=self.fault, reason=self.reason(now),
                    limits=dict(max_linear=self.max_linear, max_angular=self.max_angular,
                                allow_reverse=self.allow_reverse),
                    note='Software interlock only; not an emergency stop.')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Empty, String
    from std_srvs.srv import SetBool
    from tf2_ros import Buffer, TransformListener

    class MotionGate(Node):
        def __init__(self):
            super().__init__('motion_gate')
            p = {name: self.declare_parameter(name, default).value for name, default in dict(
                allow_motion=False, require_operator_heartbeat=True, require_localization=True,
                scan_timeout=0.5, odom_timeout=0.5, heartbeat_timeout=1.0, localization_timeout=1.0,
                cmd_timeout=0.5, max_linear=0.10, max_angular=0.40, allow_reverse=False, rate_hz=20.0,
                global_frame='map', base_frame='base_footprint').items()}
            self.logic = GateLogic(p['allow_motion'], p['require_operator_heartbeat'], p['require_localization'],
                                   p['scan_timeout'], p['odom_timeout'], p['heartbeat_timeout'],
                                   p['localization_timeout'], p['cmd_timeout'], p['max_linear'], p['max_angular'],
                                   p['allow_reverse'])
            self.frames = (p['global_frame'], p['base_frame'])
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.out = self.create_publisher(Twist, 'cmd_vel_out', 10)
            self.status_pub = self.create_publisher(String, '/team13/motion_gate/status', 10)
            self.create_subscription(Twist, 'cmd_vel_in', self.on_cmd, 10)
            self.create_subscription(LaserScan, '/scan', lambda _m: self.logic.stamp('scan', self.now()),
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', lambda _m: self.logic.stamp('odom', self.now()), 10)
            self.create_subscription(Empty, '/team13/operator_heartbeat',
                                     lambda _m: self.logic.stamp('heartbeat', self.now()),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
            self.create_service(SetBool, '/team13/motion_gate/authorize', self.on_authorize)
            self.create_timer(1.0 / p['rate_hz'], self.on_timer)
            self.create_timer(0.5, self.on_status)
            self.get_logger().warn('Motion gate started NOT AUTHORIZED (allow_motion=%s). Software interlock '
                                   'only: keep the physical emergency stop within reach.' % p['allow_motion'])

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_cmd(self, msg):
            self.logic.stamp('cmd', self.now(), (msg.linear.x, msg.angular.z))

        def on_authorize(self, request, response):
            response.success, response.message = self.logic.request(request.data, self.now())
            self.get_logger().warn(f'authorize({request.data}): {response.message}')
            return response

        def on_timer(self):
            now = self.now()
            try:
                t = self.tf.lookup_transform(*self.frames, Time())
                stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                # AMCL future-dates map->odom by transform_tolerance; accept stamps up to 1 s ahead.
                if now - stamp <= self.logic.timeouts['localization'] and stamp - now <= 1.0:
                    self.logic.stamp('localization', now)
            except Exception:  # TF not (yet) available -> localization check stays stale
                pass
            was_authorized = self.logic.authorized
            out = self.logic.step(now)
            if was_authorized and not self.logic.authorized:
                self.get_logger().error(f'Motion gate FAULT: {self.logic.fault}; zero velocity published')
            if out is not None:
                msg = Twist()
                msg.linear.x, msg.angular.z = out
                self.out.publish(msg)

        def on_status(self):
            self.status_pub.publish(String(data=json.dumps(self.logic.status(self.now()))))

    rclpy.init()
    node = MotionGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:  # best effort: a final zero on shutdown (not a safety guarantee)
            node.out.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
