"""A failed entry may retreat once; unsafe conditions retain the stop lock."""
from concurrent.futures import Future
from types import SimpleNamespace as NS

from action_msgs.msg import GoalStatus
from std_msgs.msg import String

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_motion_watchdog import Goal, Harness


class RetreatHarness(Harness):
    on_entry_navigation_failure = ElevatorEntryMapDiff.on_entry_navigation_failure
    send_nav_goal = ElevatorEntryMapDiff.send_nav_goal
    elevator_local_to_world = ElevatorEntryMapDiff.elevator_local_to_world
    get_hokuyo_obstacles = ElevatorEntryMapDiff.get_hokuyo_obstacles

    def announce(self, event):
        self.announced.append(event)

    def __init__(self, monkeypatch):
        super().__init__(monkeypatch)
        self.use_door_based_elevator = True
        self.manual_exit_local_x = 0.0
        self.manual_exit_local_y = -1.2
        self.exit_keep_inward_heading = True
        self.elevator_geometry_valid = True
        self.robot_y = 0.0
        self.announced = []


def abort_entry(h):
    first = h.accepted_goal()
    h.nav_client.future = Future()
    first.result.set_result(NS(status=GoalStatus.STATUS_ABORTED))
    return first


def test_nav_abort_retreats_to_door_outside(monkeypatch):
    h = RetreatHarness(monkeypatch)
    abort_entry(h)
    assert not h.stop_active
    assert h.operation_phase == 'EXITING'
    assert len(h.nav_client.sent) == 2
    assert h.nav_client.sent[-1].pose.pose.position.y == -1.2
    assert h.announced == ['entry_retreat']
    assert any(e['event'] == 'entry_retreat_requested' for e in h.events())
    second = Goal()
    h.nav_client.future.set_result(second)
    h.robot_y = -1.2
    second.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert not h.stop_active and h.operation_phase == 'FINISHED'
    assert h.results[-1].startswith('NG_ENTRY_RETREATED')


def test_closed_door_blocks_retreat_and_latches(monkeypatch):
    h = RetreatHarness(monkeypatch)
    first = h.accepted_goal()
    h.door_state_callback(String(data='CLOSED,confirmed_open=0,inputs_valid=1'))
    first.result.set_result(NS(status=GoalStatus.STATUS_ABORTED))
    assert h.stop_active and h.operation_phase == 'STOP_LATCHED'
    assert len(h.nav_client.sent) == 1


def test_retreat_failure_latches_without_another_retreat(monkeypatch):
    h = RetreatHarness(monkeypatch)
    abort_entry(h)
    second = Goal()
    h.nav_client.future.set_result(second)
    second.result.set_result(NS(status=GoalStatus.STATUS_ABORTED))
    assert h.stop_active and h.operation_phase == 'STOP_LATCHED'
    assert len(h.nav_client.sent) == 2


def test_abort_while_already_outside_finishes_without_motion(monkeypatch):
    h = RetreatHarness(monkeypatch)
    h.robot_y = -1.0
    abort_entry(h)
    assert not h.stop_active and h.operation_phase == 'FINISHED'
    assert len(h.nav_client.sent) == 1


def test_missing_foot_scan_blocks_automatic_retreat(monkeypatch):
    h = RetreatHarness(monkeypatch)
    h.hokuyo_scan_topic = '/hokuyo_scan'
    h.latest_hokuyo_scan = None
    h.latest_hokuyo_receipt = None
    abort_entry(h)
    assert h.stop_active and h.operation_phase == 'STOP_LATCHED'
    assert len(h.nav_client.sent) == 1


def test_door_closing_during_retreat_requests_stop(monkeypatch):
    h = RetreatHarness(monkeypatch)
    abort_entry(h)
    second = Goal()
    h.nav_client.future.set_result(second)
    h.door_state_callback(String(data='CLOSED,confirmed_open=0,inputs_valid=1'))
    h.watchdog_tick()
    assert h.stop_active and h.stop_reason == 'DOOR_NOT_CONFIRMED_OPEN'
    assert second.cancel_calls == 1


def test_retreat_check_exception_latches_stop(monkeypatch):
    h = RetreatHarness(monkeypatch)
    def broken_scan():
        raise RuntimeError('sensor failure')
    h.get_hokuyo_obstacles = broken_scan
    abort_entry(h)
    assert h.stop_active and h.stop_reason.startswith('ENTRY_RETREAT_EXCEPTION')
    assert len(h.nav_client.sent) == 1
