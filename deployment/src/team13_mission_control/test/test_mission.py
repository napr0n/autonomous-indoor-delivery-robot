"""Synthetic unit tests of the mission state machine and destination file (no ROS, no robot)."""
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from team13_mission_control import destinations as dm  # noqa: E402
from team13_mission_control.mission import (MissionConflict, MissionController, State,  # noqa: E402
                                            STATUS_ABORTED, STATUS_CANCELED, STATUS_SUCCEEDED)

CONFIG = Path(__file__).resolve().parents[1] / 'config/destinations.yaml'
MAP = Path(__file__).resolve().parents[2] / 'team13_robot_bringup/maps/office_explored_20261123.yaml'


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeGoal:
    def __init__(self, backend, destination, callbacks):
        self.backend, self.destination, self.cb = backend, destination, callbacks
        self.cancel_requested = False

    def cancel(self, on_done):
        self.cancel_requested = True
        self.backend.pending.append(lambda: on_done(True))


class FakeBackend:
    """Defers every callback (like rclpy futures) until flush()."""

    def __init__(self):
        self.ready, self.goals, self.pending = True, [], []

    def server_ready(self):
        return self.ready

    def send_goal(self, destination, on_accept, on_feedback, on_result):
        goal = FakeGoal(self, destination, dict(accept=on_accept, feedback=on_feedback, result=on_result))
        self.goals.append(goal)
        return goal

    def flush(self):
        while self.pending:
            self.pending.pop(0)()


def make(**options):
    clock, backend = Clock(), FakeBackend()
    events = []
    controller = MissionController(dm.load(CONFIG), backend, clock=clock, listener=events.append, **options)
    return controller, backend, clock, events


def accept(goal):
    goal.cb['accept'](True)


def feedback(goal, remaining=1.0, recoveries=0):
    goal.cb['feedback'](dict(distance_remaining_m=remaining, number_of_recoveries=recoveries,
                             estimated_time_remaining_s=5, navigation_time_s=1, x=0, y=0, yaw=0,
                             frame_id='map'))


def test_destination_file_loads_and_names_normalize():
    d = dm.load(CONFIG)
    assert d.names() == ['Home', 'Hallway', 'South Room', 'North Room']
    assert d.lookup('north_room').name == 'North Room'
    assert d.lookup('  SOUTH-room ').name == 'South Room'
    assert d.lookup('start').name == 'Home'
    with pytest.raises(dm.DestinationError, match='Unknown destination "Kitchen"'):
        d.lookup('Kitchen')
    with pytest.raises(dm.DestinationError):
        d.lookup('')


def test_destination_file_rejects_bad_entries():
    good = yaml.safe_load(CONFIG.read_text())
    for mutate, message in [
        (lambda c: c['destinations'][1].update(x='east'), 'must be a number'),
        (lambda c: c['destinations'][1].update(yaw=7.0), 'yaw must be in'),
        (lambda c: c['destinations'].append(dict(good['destinations'][0])), 'duplicate name'),
        (lambda c: c['destinations'][1].update(aliases=['home']), 'collides'),
        (lambda c: c.update(home='Garage'), 'home "Garage"'),
        (lambda c: c['destinations'][1].update(z=1.0), 'unknown keys'),
        (lambda c: c.update(schema_version=2), 'schema_version'),
    ]:
        config = yaml.safe_load(CONFIG.read_text())
        mutate(config)
        with pytest.raises(dm.DestinationError, match=message):
            dm.parse(config)


def test_destinations_pass_static_map_check():
    from team13_mission_control.map_check import check
    ok, report = check(dm.load(CONFIG), MAP, robot_radius=0.14)
    assert ok, report
    assert report['map_sha256_matches_config']


def test_successful_mission_reports_feedback_and_history():
    c, b, clock, events = make()
    c.start('North Room')
    assert c.state == State.SENDING
    accept(b.goals[0])
    assert c.state == State.ACTIVE
    feedback(b.goals[0], remaining=2.5, recoveries=1)
    assert c.snapshot()['feedback']['distance_remaining_m'] == 2.5
    clock.t += 30
    b.goals[0].cb['result'](STATUS_SUCCEEDED)
    assert c.state == State.SUCCEEDED
    assert c.history[-1]['outcome'] == 'SUCCEEDED' and c.history[-1]['recoveries'] == 1
    assert c.history[-1]['duration_s'] == 30


def test_rejected_aborted_and_external_cancel():
    c, b, _, _ = make()
    c.start('Hallway')
    b.goals[0].cb['accept'](False)
    assert c.state == State.REJECTED
    c.start('Hallway')
    accept(b.goals[1])
    b.goals[1].cb['result'](STATUS_ABORTED)
    assert c.state == State.FAILED
    c.start('Hallway')
    accept(b.goals[2])
    b.goals[2].cb['result'](STATUS_CANCELED)
    assert c.state == State.CANCELED and 'outside this interface' in c.detail


def test_conflicting_mission_is_refused():
    c, b, _, _ = make()
    c.start('North Room')
    with pytest.raises(MissionConflict):
        c.start('South Room')
    accept(b.goals[0])
    with pytest.raises(MissionConflict):
        c.start('South Room')
    assert len(b.goals) == 1 and c.destination.name == 'North Room'


def test_unknown_destination_sends_nothing():
    c, b, _, _ = make()
    with pytest.raises(dm.DestinationError):
        c.start('Garage')
    assert not b.goals and c.state == State.IDLE


def test_server_unavailable_and_preflight_refusal():
    c, b, _, _ = make()
    b.ready = False
    c.start('Home')
    assert c.state == State.UNAVAILABLE and not b.goals
    c, b, _, _ = make(preflight=lambda: (False, 'motion not authorized'))
    c.start('Home')
    assert c.state == State.REJECTED and 'motion not authorized' in c.detail and not b.goals


def test_cancel_waits_for_nav2_confirmation():
    c, b, _, _ = make()
    c.start('South Room')
    accept(b.goals[0])
    assert c.cancel()
    assert c.state == State.CANCELING and b.goals[0].cancel_requested
    assert 'not an emergency stop' in c.detail
    b.flush()
    b.goals[0].cb['result'](STATUS_CANCELED)
    assert c.state == State.CANCELED
    assert not c.cancel()  # nothing active


def test_cancel_while_sending_cancels_on_acceptance():
    c, b, _, _ = make()
    c.start('South Room')
    c.cancel()
    assert not b.goals[0].cancel_requested
    accept(b.goals[0])
    assert b.goals[0].cancel_requested
    b.goals[0].cb['result'](STATUS_CANCELED)
    assert c.state == State.CANCELED


def test_pause_cancels_and_resume_resends_same_destination():
    c, b, _, _ = make()
    c.start('North Room')
    accept(b.goals[0])
    assert c.pause()
    b.goals[0].cb['result'](STATUS_CANCELED)
    assert c.state == State.PAUSED and c.snapshot()['paused_destination'] == 'North Room'
    c.resume()
    assert len(b.goals) == 2 and b.goals[1].destination.name == 'North Room'
    assert c.state == State.SENDING
    with pytest.raises(MissionConflict):
        c.resume()


def test_goal_reached_during_pause_is_success_not_paused():
    c, b, _, _ = make()
    c.start('North Room')
    accept(b.goals[0])
    c.pause()
    b.goals[0].cb['result'](STATUS_SUCCEEDED)
    assert c.state == State.SUCCEEDED and c.paused_destination is None


def test_return_home_cancels_first_then_sends_home():
    c, b, _, _ = make()
    c.start('South Room')
    accept(b.goals[0])
    assert c.return_home() is None
    assert len(b.goals) == 1 and b.goals[0].cancel_requested
    b.goals[0].cb['result'](STATUS_CANCELED)
    assert len(b.goals) == 2 and b.goals[1].destination.name == 'Home'
    assert c.state == State.SENDING
    # A late callback from the canceled goal must not touch the Home mission.
    b.goals[0].cb['result'](STATUS_SUCCEEDED)
    assert c.state == State.SENDING
    c.return_home()  # second press while SENDING home: cancel + resend home, still one mission
    accept(b.goals[1])
    b.goals[1].cb['result'](STATUS_CANCELED)
    assert b.goals[-1].destination.name == 'Home'


def test_return_home_when_idle_goes_directly():
    c, b, _, _ = make()
    c.return_home()
    assert b.goals[0].destination.name == 'Home'


def test_acceptance_timeout_then_late_acceptance_is_canceled():
    c, b, clock, _ = make(accept_timeout_s=5)
    c.start('Hallway')
    clock.t += 6
    c.tick()
    assert c.state == State.UNAVAILABLE
    accept(b.goals[0])
    assert b.goals[0].cancel_requested and c.state == State.UNAVAILABLE
    c.start('Hallway')  # new mission; a late acceptance of the old one cannot affect it
    accept(b.goals[0])
    assert c.state == State.SENDING


def test_feedback_loss_cancels_and_reports_comm_lost():
    c, b, clock, _ = make(feedback_timeout_s=5)
    c.start('Hallway')
    accept(b.goals[0])
    clock.t += 4
    feedback(b.goals[0])
    clock.t += 4
    c.tick()
    assert c.state == State.ACTIVE
    clock.t += 2
    c.tick()
    assert c.state == State.CANCELING and b.goals[0].cancel_requested
    b.goals[0].cb['result'](STATUS_CANCELED)
    assert c.state == State.COMM_LOST


def test_unconfirmed_cancel_reports_comm_lost_with_estop_warning():
    c, b, clock, _ = make(cancel_timeout_s=10)
    c.start('Hallway')
    accept(b.goals[0])
    c.cancel()
    clock.t += 11
    c.tick()
    assert c.state == State.COMM_LOST and 'emergency stop' in c.detail


def test_mission_timeout():
    c, b, clock, _ = make(mission_timeout_s=60, feedback_timeout_s=1e9)
    c.start('North Room')
    accept(b.goals[0])
    clock.t += 61
    c.tick()
    assert c.state == State.CANCELING
    b.goals[0].cb['result'](STATUS_CANCELED)
    assert c.state == State.TIMED_OUT


def test_every_emitted_transition_is_legal():
    c, b, clock, events = make()
    c.start('Home')
    accept(b.goals[0])
    c.pause()
    b.goals[0].cb['result'](STATUS_CANCELED)
    c.resume()
    accept(b.goals[1])
    b.goals[1].cb['result'](STATUS_ABORTED)
    states = [e['state'] for e in events if e['kind'] == 'state']
    assert states == ['SENDING', 'ACTIVE', 'CANCELING', 'PAUSED', 'SENDING', 'ACTIVE', 'FAILED']
