"""Non-blocking bridge between a Tkinter event loop and the ROS 2 mission adapter.

An existing mission-control GUI keeps its own layout and any standalone simulator. This
bridge adds a second, clearly labelled mode ("ROS 2 / Nav2") in which every displayed value
comes from Nav2 (state, distance remaining, Nav2 ETA, recoveries, pose), never from the GUI's
own simulated progress. Usage inside an existing Tk application:

    bridge = TkMissionBridge(root, on_status=update_widgets, on_event=append_history)
    bridge.connect()                 # starts the ROS thread; returns immediately
    bridge.go_to('North Room')       # button handlers: go_to / cancel / pause / resume / return_home
    ...
    bridge.disconnect()              # on window close

Callbacks run on the Tk thread via root.after(); no ROS call ever blocks the Tk loop.
"""
import queue

from .mission import BUSY, TERMINAL, State  # noqa: F401  (re-exported for GUI code)

__all__ = ['TkMissionBridge', 'BUSY', 'TERMINAL', 'State', 'MODE_ROS', 'MODE_STANDALONE']

MODE_STANDALONE = 'STANDALONE SIMULATED MODE — positions and progress are simulated by the GUI'
MODE_ROS = 'ROS 2 / Nav2 MODE — values reported by the navigation stack'


class TkMissionBridge:
    def __init__(self, root, on_status=None, on_event=None, on_error=None, poll_ms=100,
                 adapter_factory=None, **adapter_options):
        self.root, self.poll_ms = root, poll_ms
        self.on_status = on_status or (lambda status: None)
        self.on_event = on_event or (lambda event: None)
        self.on_error = on_error or (lambda message: None)
        self._factory = adapter_factory
        self._options = adapter_options
        self.adapter = None
        self._job = None
        self._errors = queue.Queue()  # filled on the ROS thread, drained on the Tk thread

    @property
    def mode_label(self):
        return MODE_ROS if self.adapter else MODE_STANDALONE

    def connect(self):
        if self.adapter:
            return
        if self._factory is None:
            from .ros_adapter import MissionAdapter
            self._factory = MissionAdapter
        self.adapter = self._factory(**self._options)
        self.adapter.start(wait_s=0)  # never block the Tk loop on rclpy start-up
        self._startup_reported = False
        self._poll()

    def disconnect(self):
        if self._job is not None:
            self.root.after_cancel(self._job)
            self._job = None
        if self.adapter:
            adapter, self.adapter = self.adapter, None
            adapter.shutdown()

    def _poll(self):
        if not self.adapter:
            return
        self.adapter.touch()  # Tk loop alive -> operator heartbeat may be published
        while not self._errors.empty():
            self.on_error(self._errors.get_nowait())
        if not self._startup_reported and self.adapter.startup_error():
            self._startup_reported = True
            self.on_error(f'ROS 2 adapter failed to start: {self.adapter.startup_error()}')
        for event in self.adapter.events():
            self.on_event(event)
        self.on_status(self.adapter.status())
        self._job = self.root.after(self.poll_ms, self._poll)

    def _call(self, method, *args):
        if not self.adapter:
            self.on_error('Not connected to ROS 2 (standalone mode)')
            return
        future = getattr(self.adapter, method)(*args)

        # Never touch Tk from the ROS thread: queue the error for the next _poll().
        future.add_done_callback(
            lambda f: f.exception() is not None and self._errors.put(str(f.exception())))

    def go_to(self, name):
        self._call('go_to', name)

    def cancel(self):
        self._call('cancel')

    def pause(self):
        self._call('pause')

    def resume(self):
        self._call('resume')

    def return_home(self):
        self._call('return_home')

    def software_stop(self):
        """Cancel + withdraw motion-gate authorization. Not an emergency stop."""
        self._call('software_stop')
