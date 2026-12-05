from types import SimpleNamespace as NS

import pytest
from std_msgs.msg import String

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_non_latched_stop import node


def automatic_node(monkeypatch):
    h = node(monkeypatch)
    h.auto_start_on_closed = True
    h.auto_start_consumed = False
    h.entry_enabled = False
    h.maybe_start_on_closed_door = ElevatorEntryMapDiff.maybe_start_on_closed_door.__get__(h)
    return h


def closed(h):
    h.door_state_callback(String(data='CLOSED,confirmed_closed=1,confirmed_open=0,inputs_valid=1'))


@pytest.mark.parametrize('state', ['OPEN', 'UNKNOWN', 'BLOCKED', 'CLOSED'])
def test_waits_for_confirmed_closed_door(monkeypatch, state):
    h = automatic_node(monkeypatch)
    h.door_state_callback(String(data=f'{state},confirmed_closed=0,inputs_valid=1'))
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled and not h.auto_start_consumed
    assert not h.nav_client.sent


def test_closed_then_open_allows_entry_without_user_request(monkeypatch):
    h = automatic_node(monkeypatch)
    closed(h)
    h.maybe_start_on_closed_door()
    assert h.entry_enabled and h.auto_start_consumed and not h.stop_active
    assert not h.submit_navigation(0., 1., 'entry')
    h.fresh()  # Fresh confirmed OPEN from the door observer.
    assert h.submit_navigation(0., 1., 'entry')


def test_never_repeats_after_cancel_or_completion(monkeypatch):
    h = automatic_node(monkeypatch)
    closed(h)
    h.maybe_start_on_closed_door()
    h.request_motion_stop()
    closed(h)
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled and h.auto_start_consumed
    assert not h.stop_active and not h.nav_client.sent


def test_cancel_before_closed_disarms_automatic_run(monkeypatch):
    h = automatic_node(monkeypatch)
    h.request_motion_stop()
    closed(h)
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled and h.auto_start_consumed


def test_stale_pose_does_not_trigger_automatic_run(monkeypatch):
    h = automatic_node(monkeypatch)
    closed(h)
    h.now += 2.
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled and not h.auto_start_consumed


def test_invalid_start_remains_armed_until_position_is_outside(monkeypatch):
    h = automatic_node(monkeypatch)
    h.robot_y = 1.
    closed(h)
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled and not h.auto_start_consumed
    h.robot_y = -1.
    h.maybe_start_on_closed_door()
    assert h.entry_enabled and h.auto_start_consumed


def test_manual_profiles_do_not_auto_start(monkeypatch):
    h = automatic_node(monkeypatch)
    h.auto_start_on_closed = False
    closed(h)
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled and not h.auto_start_consumed
