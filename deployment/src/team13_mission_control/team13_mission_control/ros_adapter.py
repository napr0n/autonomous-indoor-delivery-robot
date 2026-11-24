"""ROS 2 mission-control adapter: named destinations -> Nav2 /navigate_to_pose.

Thread model: rclpy runs in ONE background thread with its own Context. Public methods are
thread-safe; they enqueue a command executed on the ROS thread and return a
concurrent.futures.Future. GUIs must not block on those futures; poll events() instead
(see tk_bridge.py). Uses Nav2's existing action server only: no planner or controller here.
"""
from concurrent.futures import Future
import json
import math
from pathlib import Path
import queue
import threading
import time

from . import destinations as destinations_module
from .mission import MissionController, State

ACTION_NAME = '/navigate_to_pose'
HEARTBEAT_TOPIC = '/team13/operator_heartbeat'
GATE_STATUS_TOPIC = '/team13/motion_gate/status'
GATE_AUTHORIZE_SERVICE = '/team13/motion_gate/authorize'


def _duration_s(d):
    return d.sec + d.nanosec * 1e-9


def feedback_to_dict(fb):
    p, q = fb.current_pose.pose.position, fb.current_pose.pose.orientation
    return dict(distance_remaining_m=round(float(fb.distance_remaining), 3),
                estimated_time_remaining_s=round(_duration_s(fb.estimated_time_remaining), 1),
                navigation_time_s=round(_duration_s(fb.navigation_time), 1),
                number_of_recoveries=int(fb.number_of_recoveries),
                x=round(p.x, 3), y=round(p.y, 3),
                yaw=round(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), 3),
                frame_id=fb.current_pose.header.frame_id)


class _Nav2Goal:
    """One sent goal; cancel() always targets this goal, never a newer one."""

    def __init__(self):
        self.handle = None

    def cancel(self, on_done):
        if self.handle is None:
            on_done(False)
            return
        future = self.handle.cancel_goal_async()
        future.add_done_callback(
            lambda f: on_done(f.exception() is None and len(f.result().goals_canceling) > 0))


class Nav2Backend:
    """MissionController backend over rclpy's ActionClient. Runs only on the ROS thread."""

    def __init__(self, node, frame_id, action_name=ACTION_NAME):
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose
        self.node, self.frame_id, self._goal_type = node, frame_id, NavigateToPose
        self.client = ActionClient(node, NavigateToPose, action_name)

    def server_ready(self):
        return self.client.server_is_ready()

    def send_goal(self, destination, on_accept, on_feedback, on_result):
        goal = self._goal_type.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = destination.x, destination.y
        o = goal.pose.pose.orientation
        o.x, o.y, o.z, o.w = destination.quaternion()
        sent = _Nav2Goal()
        future = self.client.send_goal_async(
            goal, feedback_callback=lambda msg: on_feedback(feedback_to_dict(msg.feedback)))

        def accepted(f):
            if f.exception() is not None:  # transport failure
                on_accept(False, f'({f.exception()})')
                return
            handle = f.result()
            if not handle.accepted:
                on_accept(False)
                return
            sent.handle = handle
            on_accept(True)
            handle.get_result_async().add_done_callback(
                lambda r: on_result(r.result().status) if r.exception() is None
                else on_result(-1, f'({r.exception()})'))
        future.add_done_callback(accepted)
        return sent


class MissionAdapter:
    """Thread-safe facade used by the CLI, the GUI bridge and the simulation tests."""

    def __init__(self, destinations_file=None, event_log=None, require_motion_gate=False,
                 publish_heartbeat=False, heartbeat_requires_touch=True, node_name='team13_mission_control',
                 **controller_options):
        self.destinations = destinations_module.load(destinations_file)
        self.require_motion_gate = require_motion_gate
        self.publish_heartbeat = publish_heartbeat
        self.heartbeat_requires_touch = heartbeat_requires_touch
        self._options = controller_options
        self._node_name = node_name
        self._commands = queue.Queue()
        self._events = queue.Queue()
        self._lock = threading.Lock()
        self._snapshot = dict(state=State.IDLE.value, connected=False)
        self._gate = None
        self._gate_received = None
        self._touched = time.monotonic()
        self._log = Path(event_log).open('a') if event_log else None
        self._thread = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._startup_error = None

    # ------------------------------------------------------------ lifecycle
    def start(self, wait_s=10.0):
        """Start the ROS thread. Returns True once the node is running (server may be absent).

        wait_s=0 returns immediately (GUI use); check startup_error() afterwards.
        """
        self._thread = threading.Thread(target=self._run, name='team13-mission-ros', daemon=True)
        self._thread.start()
        if wait_s <= 0:
            return False
        self._ready.wait(wait_s)
        if self._startup_error:
            raise RuntimeError(self._startup_error)
        return self._ready.is_set()

    def startup_error(self):
        return self._startup_error

    def shutdown(self, cancel_active=True, timeout_s=5.0):
        """Stop the ROS thread; optionally request cancellation of an active mission first."""
        if cancel_active and self.status().get('state') in ('SENDING', 'ACTIVE'):
            self.cancel()
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and self.status().get('state') in ('SENDING', 'ACTIVE', 'CANCELING'):
                time.sleep(0.1)
        self._stop.set()
        if self._thread:
            self._thread.join(timeout_s)
        if self._log:
            self._log.close()
            self._log = None

    def _run(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Empty, String
        from std_srvs.srv import SetBool
        context = rclpy.Context()
        try:
            rclpy.init(context=context)
            node = rclpy.create_node(self._node_name, context=context)
            backend = Nav2Backend(node, self.destinations.frame_id)
            self.controller = MissionController(
                self.destinations, backend, preflight=self._preflight if self.require_motion_gate else None,
                listener=self._record, **self._options)
            heartbeat = node.create_publisher(Empty, HEARTBEAT_TOPIC, QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE)) if self.publish_heartbeat else None
            node.create_subscription(String, GATE_STATUS_TOPIC, self._gate_status, 10)
            self._lock_client = node.create_client(SetBool, GATE_AUTHORIZE_SERVICE)
            self._set_bool = SetBool

            def periodic():
                self._drain_commands()
                self.controller.tick()
                if heartbeat is not None and (not self.heartbeat_requires_touch
                                              or time.monotonic() - self._touched < 1.0):
                    heartbeat.publish(Empty())
                snap = self.controller.snapshot()
                snap['connected'] = backend.server_ready()
                snap['motion_gate'] = self._gate_summary()
                with self._lock:
                    self._snapshot = snap
            node.create_timer(0.1, periodic)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            self._ready.set()
            while not self._stop.is_set() and context.ok():
                executor.spin_once(timeout_sec=0.05)
            executor.shutdown()
            node.destroy_node()
        except Exception as error:  # surface startup failures to the caller
            self._startup_error = f'{type(error).__name__}: {error}'
            self._ready.set()
        finally:
            if context.ok():
                rclpy.shutdown(context=context)

    # ------------------------------------------------------------ motion gate (hardware mode)
    def _gate_status(self, msg):
        try:
            self._gate, self._gate_received = json.loads(msg.data), time.monotonic()
        except ValueError:
            self._gate, self._gate_received = None, time.monotonic()

    def _gate_summary(self):
        if self._gate_received is None:
            return None
        return dict(age_s=round(time.monotonic() - self._gate_received, 2),
                    motion_permitted=bool(self._gate and self._gate.get('motion_permitted')),
                    reason=(self._gate or {}).get('reason', 'unparseable status'))

    def _preflight(self):
        summary = self._gate_summary()
        if summary is None:
            return False, f'no motion-gate status on {GATE_STATUS_TOPIC}'
        if summary['age_s'] > 2.0:
            return False, f'motion-gate status is stale ({summary["age_s"]} s)'
        if not summary['motion_permitted']:
            return False, f'motion not authorized: {summary["reason"]}'
        return True, ''

    # ------------------------------------------------------------ commands (any thread)
    def _submit(self, name, *args):
        future = Future()
        if self._thread is None or not self._thread.is_alive():
            future.set_exception(RuntimeError('Mission adapter is not running'))
            return future
        self._commands.put((name, args, future))
        return future

    def _drain_commands(self):
        while True:
            try:
                name, args, future = self._commands.get_nowait()
            except queue.Empty:
                return
            try:
                target = self if name.startswith('_cmd_') else self.controller
                future.set_result(getattr(target, name)(*args))
            except Exception as error:  # DestinationError, MissionConflict, ...
                self._record(dict(kind='command_refused', command=name, args=list(args),
                                  error=str(error), wall_time=time.time()))
                future.set_exception(error)

    def go_to(self, name):
        return self._submit('start', name)

    def cancel(self):
        return self._submit('cancel')

    def pause(self):
        return self._submit('pause')

    def resume(self):
        return self._submit('resume')

    def return_home(self):
        return self._submit('return_home')

    def lock_motion(self):
        """Ask the robot's motion gate to WITHDRAW authorization (never grants it)."""
        return self._submit('_cmd_lock_motion')

    def software_stop(self):
        """Cancel any mission and withdraw motion authorization. NOT an emergency stop."""
        self._submit('cancel')
        return self._submit('_cmd_lock_motion')

    def _cmd_lock_motion(self):  # runs on the ROS thread
        if not self._lock_client.service_is_ready():
            self._record(dict(kind='motion_lock', success=False, wall_time=time.time(),
                              message=f'{GATE_AUTHORIZE_SERVICE} not available (no motion gate, e.g. simulation)'))
            return False
        future = self._lock_client.call_async(self._set_bool.Request(data=False))
        future.add_done_callback(lambda f: self._record(dict(
            kind='motion_lock', wall_time=time.time(),
            success=f.exception() is None and f.result().success,
            message=str(f.exception()) if f.exception() else f.result().message)))
        return True

    def touch(self):
        """Operator-interface liveness for the heartbeat (call from the GUI event loop)."""
        self._touched = time.monotonic()

    def status(self):
        with self._lock:
            return dict(self._snapshot)

    def events(self):
        """Drain queued events (non-blocking)."""
        items = []
        while True:
            try:
                items.append(self._events.get_nowait())
            except queue.Empty:
                return items

    def _record(self, event):
        self._events.put(event)
        if self._log:
            self._log.write(json.dumps(event, default=str) + '\n')
            self._log.flush()
