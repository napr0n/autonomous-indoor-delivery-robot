"""ROS-independent mission state machine for named-destination delivery missions.

The controller owns mission state; a backend (Nav2 action client in ros_adapter.py, or a
fake in tests) performs the navigation. All methods must be called from ONE thread (the
adapter's ROS executor thread). Backend callbacks carry the mission id, so callbacks from
an earlier mission can never change the state of a newer one.

Semantics (documented in docs/physical_deployment/MISSION_CONTROL_ADAPTER.md):
  * One mission at a time. start() while a mission is SENDING/ACTIVE/CANCELING raises
    MissionConflict; return_home() is the only call that replaces an active mission, and it
    sends Home only after Nav2 confirms the cancellation.
  * pause() cancels the active Nav2 goal and remembers the destination; resume() sends a NEW
    goal to the same destination, planned from wherever the robot stopped. Nav2 Humble's
    NavigateToPose has no native pause.
  * cancel()/pause() are software requests to Nav2. They are NOT an emergency stop.
"""
from enum import Enum
import time


class State(str, Enum):
    IDLE = 'IDLE'
    SENDING = 'SENDING'          # goal sent, waiting for Nav2 to accept or reject it
    ACTIVE = 'ACTIVE'            # Nav2 accepted the goal and is navigating
    CANCELING = 'CANCELING'      # cancel requested, waiting for Nav2's terminal result
    PAUSED = 'PAUSED'            # goal canceled by pause(); resume() resends it
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'            # Nav2 aborted the goal (e.g. no path, recoveries exhausted)
    CANCELED = 'CANCELED'
    REJECTED = 'REJECTED'        # refused by Nav2 or by a local preflight check
    TIMED_OUT = 'TIMED_OUT'      # mission time limit reached; goal canceled
    UNAVAILABLE = 'UNAVAILABLE'  # navigation action server not available / no response
    COMM_LOST = 'COMM_LOST'      # feedback stopped or cancel not confirmed


BUSY = frozenset({State.SENDING, State.ACTIVE, State.CANCELING})
TERMINAL = frozenset({State.SUCCEEDED, State.FAILED, State.CANCELED, State.REJECTED,
                      State.TIMED_OUT, State.UNAVAILABLE, State.COMM_LOST})

# Allowed transitions; anything else is a programming error and raises.
TRANSITIONS = {
    State.IDLE: {State.SENDING, State.REJECTED, State.UNAVAILABLE},
    State.SENDING: {State.ACTIVE, State.REJECTED, State.UNAVAILABLE, State.CANCELING},
    State.ACTIVE: {State.SUCCEEDED, State.FAILED, State.CANCELED, State.CANCELING},
    State.CANCELING: {State.CANCELED, State.PAUSED, State.TIMED_OUT, State.COMM_LOST,
                      State.SUCCEEDED, State.FAILED, State.SENDING, State.REJECTED,
                      State.UNAVAILABLE},
    State.PAUSED: {State.SENDING, State.IDLE, State.REJECTED, State.UNAVAILABLE},
}
for _terminal in TERMINAL:
    TRANSITIONS[_terminal] = {State.SENDING, State.IDLE, State.REJECTED, State.UNAVAILABLE}

# Nav2 action result status codes (action_msgs/msg/GoalStatus).
STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6

E_STOP_WARNING = ('Software cancel is not an emergency stop. If the robot is still moving, '
                  'use the independent physical emergency stop.')


class MissionConflict(RuntimeError):
    """A mission is already in progress."""


class MissionController:
    def __init__(self, destinations, backend, clock=time.monotonic, preflight=None,
                 accept_timeout_s=5.0, feedback_timeout_s=5.0, cancel_timeout_s=10.0,
                 mission_timeout_s=600.0, listener=None):
        self.destinations = destinations
        self.backend = backend
        self.clock = clock
        self.preflight = preflight  # callable() -> (ok, reason), e.g. motion-gate check
        self.accept_timeout_s = accept_timeout_s
        self.feedback_timeout_s = feedback_timeout_s
        self.cancel_timeout_s = cancel_timeout_s
        self.mission_timeout_s = mission_timeout_s
        self.listeners = [listener] if listener else []
        self.state = State.IDLE
        self.mission_id = 0
        self.destination = None
        self.detail = ''
        self.feedback = {}
        self.history = []
        self.paused_destination = None
        self._cancel_reason = None
        self._next_destination = None
        self._sent_at = self._accepted_at = self._last_feedback_at = self._cancel_at = None
        self._goal = None
        self._recoveries = 0

    # ----------------------------------------------------------------- reporting
    def _emit(self, kind, **data):
        event = dict(kind=kind, wall_time=time.time(), mission_id=self.mission_id,
                     state=self.state.value,
                     destination=self.destination.name if self.destination else None, **data)
        for listener in self.listeners:
            listener(event)

    def _set(self, state, detail=''):
        if state not in TRANSITIONS[self.state]:
            raise AssertionError(f'Illegal mission transition {self.state.value} -> {state.value}')
        self.state, self.detail = state, detail
        self._emit('state', detail=detail)
        if state in TERMINAL or state == State.PAUSED:
            started = self._sent_at
            self.history.append(dict(
                mission_id=self.mission_id, destination=self.destination.name if self.destination else None,
                outcome=state.value, detail=detail, recoveries=self._recoveries,
                duration_s=round(self.clock() - started, 2) if started is not None else None,
                finished_wall_time=time.time()))

    def busy(self):
        return self.state in BUSY

    def snapshot(self):
        now = self.clock()
        return dict(state=self.state.value, mission_id=self.mission_id,
                    destination=self.destination.name if self.destination else None,
                    detail=self.detail, feedback=dict(self.feedback),
                    elapsed_s=round(now - self._sent_at, 1) if self._sent_at and self.busy() else None,
                    feedback_age_s=(round(now - self._last_feedback_at, 2)
                                    if self._last_feedback_at and self.state == State.ACTIVE else None),
                    paused_destination=self.paused_destination.name if self.paused_destination else None,
                    history=list(self.history[-20:]))

    # ----------------------------------------------------------------- commands
    def start(self, name):
        """Start a mission to a named destination. Raises DestinationError or MissionConflict."""
        destination = self.destinations.lookup(name)
        if self.busy():
            raise MissionConflict(
                f'Mission {self.mission_id} to {self.destination.name} is {self.state.value}; '
                'cancel it (or use Return Home) before starting another.')
        self._begin(destination)
        return self.mission_id

    def _begin(self, destination):
        self.mission_id += 1
        self.destination = destination
        self.feedback, self._recoveries = {}, 0
        self._cancel_reason = self._next_destination = None
        self._sent_at, self._accepted_at, self._last_feedback_at = self.clock(), None, None
        if self.paused_destination is not None and self.paused_destination != destination:
            self._emit('paused_mission_discarded', paused=self.paused_destination.name)
        self.paused_destination = None
        if self.preflight is not None:
            ok, reason = self.preflight()
            if not ok:
                self._set(State.REJECTED, f'Local preflight refused the mission: {reason}')
                return
        if not self.backend.server_ready():
            self._set(State.UNAVAILABLE, 'Navigation action server /navigate_to_pose is not available')
            return
        self._set(State.SENDING, f'Goal sent to {destination.name}')
        mid, token = self.mission_id, []
        token.append(self.backend.send_goal(
            destination,
            on_accept=lambda accepted, reason='': self._on_accept(  # backends call back asynchronously
                mid, token[0], accepted, reason),
            on_feedback=lambda feedback: self._on_feedback(mid, feedback),
            on_result=lambda status, detail='': self._on_result(mid, status, detail)))
        self._goal = token[0]

    def cancel(self):
        return self._request_cancel('operator_cancel')

    def pause(self):
        if self.state not in (State.ACTIVE, State.SENDING):
            return False
        self.paused_destination = self.destination
        return self._request_cancel('pause')

    def resume(self):
        if self.state != State.PAUSED or self.paused_destination is None:
            raise MissionConflict('No paused mission to resume')
        destination, self.paused_destination = self.paused_destination, None
        self._begin(destination)
        return self.mission_id

    def return_home(self):
        home = self.destinations.home_destination()
        if not self.busy():
            self._begin(home)
            return self.mission_id
        self._next_destination = home
        if self.state != State.CANCELING:
            self._request_cancel('return_home')
        else:
            self._emit('return_home_queued')
        return None

    def _request_cancel(self, reason):
        if self.state not in (State.ACTIVE, State.SENDING):
            return False
        self._cancel_reason = reason
        self._cancel_at = self.clock()
        was_sending = self.state == State.SENDING
        self._set(State.CANCELING, f'Cancel requested ({reason}). {E_STOP_WARNING}')
        if not was_sending:  # if still SENDING, the cancel is sent once Nav2 accepts
            mid = self.mission_id
            self._goal.cancel(lambda accepted: self._on_cancel_response(mid, accepted))
        return True

    # ----------------------------------------------------------------- backend callbacks
    def _on_accept(self, mid, goal, accepted, reason=''):
        if mid != self.mission_id or self.state != State.SENDING and self.state != State.CANCELING:
            if accepted:  # late acceptance of an abandoned goal: never let it run
                self._emit('stale_goal_canceled', stale_mission_id=mid)
                goal.cancel(lambda _ok: None)
            return
        if self.state == State.CANCELING:
            if accepted:
                goal.cancel(lambda ok: self._on_cancel_response(mid, ok))
            else:
                self._finish_cancel(State.REJECTED, f'Nav2 rejected the goal {reason}'.strip())
            return
        if not accepted:
            self._set(State.REJECTED, f'Nav2 rejected the goal {reason}'.strip())
            return
        self._accepted_at = self._last_feedback_at = self.clock()
        self._set(State.ACTIVE, f'Nav2 accepted the goal to {self.destination.name}')

    def _on_feedback(self, mid, feedback):
        if mid != self.mission_id or self.state not in (State.ACTIVE, State.CANCELING):
            return
        self._last_feedback_at = self.clock()
        self.feedback = dict(feedback)
        self._recoveries = max(self._recoveries, int(feedback.get('number_of_recoveries', 0)))

    def _on_cancel_response(self, mid, accepted):
        if mid != self.mission_id:
            return
        self._emit('cancel_response', accepted=bool(accepted))

    def _on_result(self, mid, status, detail=''):
        if mid != self.mission_id:
            return
        if self.state == State.CANCELING:
            if status == STATUS_SUCCEEDED and self._cancel_reason == 'return_home':
                home, self._next_destination, self._cancel_reason = self._next_destination, None, None
                self._set(State.SUCCEEDED, 'Goal reached before the cancel took effect')
                self._begin(home)
            elif status == STATUS_SUCCEEDED:
                self._finish_cancel(State.SUCCEEDED, 'Goal reached before the cancel took effect')
            elif status == STATUS_ABORTED and self._cancel_reason != 'return_home':
                self._finish_cancel(State.FAILED, f'Nav2 aborted the goal {detail}'.strip())
            else:
                self._finish_cancel(None, detail)
            return
        if self.state != State.ACTIVE:
            return
        if status == STATUS_SUCCEEDED:
            self._set(State.SUCCEEDED, f'Arrived at {self.destination.name}')
        elif status == STATUS_ABORTED:
            self._set(State.FAILED, ('Nav2 aborted the mission: no feasible path or recoveries '
                                     f'exhausted. {detail}').strip())
        elif status == STATUS_CANCELED:
            self._set(State.CANCELED, 'Goal canceled outside this interface (e.g. RViz or preemption)')
        else:
            self._set(State.FAILED, f'Unexpected Nav2 result status {status} {detail}'.strip())

    def _finish_cancel(self, forced_state, detail):
        reason, self._cancel_reason = self._cancel_reason, None
        if forced_state is not None:
            self._next_destination = None
            self.paused_destination = None  # nothing left to resume
            self._set(forced_state, detail)
            return
        if reason == 'pause':
            self._set(State.PAUSED, 'Paused: Nav2 goal canceled; Resume resends it from the '
                                    'current position')
        elif reason == 'timeout':
            self._set(State.TIMED_OUT, f'Mission exceeded {self.mission_timeout_s:.0f} s; goal canceled')
        elif reason == 'comm_lost':
            self._set(State.COMM_LOST, 'Navigation feedback stopped; goal canceled')
        elif reason == 'return_home':
            home, self._next_destination = self._next_destination, None
            self._set(State.CANCELED, 'Canceled for Return Home')
            self._begin(home)
        else:
            self._set(State.CANCELED, 'Mission canceled by operator')

    # ----------------------------------------------------------------- watchdogs
    def tick(self):
        """Call periodically (e.g. 10 Hz). Enforces acceptance, feedback, cancel and mission timeouts."""
        now = self.clock()
        if self.state == State.SENDING and now - self._sent_at > self.accept_timeout_s:
            self._set(State.UNAVAILABLE, f'No goal response from Nav2 within {self.accept_timeout_s:.0f} s')
        elif self.state == State.ACTIVE:
            if now - self._last_feedback_at > self.feedback_timeout_s:
                self._request_cancel('comm_lost')
            elif now - self._sent_at > self.mission_timeout_s:
                self._request_cancel('timeout')
        elif self.state == State.CANCELING and self._cancel_at is not None:
            limit = self.cancel_timeout_s + (self.accept_timeout_s if self._accepted_at is None else 0)
            if now - self._cancel_at > limit:
                self._next_destination = None
                self._cancel_reason = None
                self._set(State.COMM_LOST, f'Cancel not confirmed within {limit:.0f} s. {E_STOP_WARNING}')
