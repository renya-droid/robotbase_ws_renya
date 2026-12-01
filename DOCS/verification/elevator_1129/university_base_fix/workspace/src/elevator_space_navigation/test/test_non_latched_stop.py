from types import SimpleNamespace as NS

import pytest
from action_msgs.msg import GoalStatus
from std_msgs.msg import String

from elevator_space_navigation.stop_route import StopRoute
from test_motion_watchdog import Harness, Goal


def node(monkeypatch):
    h = Harness(monkeypatch)
    h.stop_latching_enabled = False
    h.stop_route = StopRoute(h)
    h.entry_start_topic = '/elevator_entry_start'
    return h


def test_disabled_lock_does_not_require_mux_configuration(monkeypatch):
    h = node(monkeypatch)
    h.stop_route.poll()
    assert h.stop_route.verified and not h.stop_route.snapshot()['required']
    h.entry_enabled = False
    h.entry_start_callback(NS(data=True))
    assert h.entry_enabled
    assert not any(m.data for m in h.safety_lock_pub.messages)
    assert not h.cmd_vel_pub.messages


def test_cancel_completes_without_release_and_accepts_new_start(monkeypatch):
    h = node(monkeypatch)
    goal = h.accepted_goal()
    h.request_motion_stop()
    assert h.navigation_unresolved() and goal.cancel_calls == 1
    assert not h.safety_lock_pub.messages and not h.cmd_vel_pub.messages
    h.entry_start_callback(NS(data=True))
    assert not h.entry_enabled  # Never overlap pending cancellation.
    goal.result.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    assert not h.stop_active and not h.entry_enabled
    assert h.operation_phase == 'CANCELED'
    h.entry_start_callback(NS(data=True))
    assert h.entry_enabled and not h.stop_active
    assert h.stop_reason is None and h.cancel_state == 'NONE'


def test_late_goal_acceptance_still_cancels_without_latching(monkeypatch):
    h = node(monkeypatch)
    assert h.submit_navigation(0., 1., 'entry')
    h.request_motion_stop()
    assert h.stop_active and h.nav_pending
    goal = Goal()
    h.nav_client.future.set_result(goal)
    assert goal.cancel_calls == 1
    goal.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert not h.stop_active and not h.entry_enabled
    assert not h.cmd_vel_pub.messages and not h.safety_lock_pub.messages


def test_manual_cancel_while_waiting_needs_no_reset(monkeypatch):
    h = node(monkeypatch)
    h.request_motion_stop()
    assert not h.stop_active and not h.entry_enabled
    h.entry_start_callback(NS(data=True))
    assert h.entry_enabled


@pytest.mark.parametrize('door', ['CLOSED', 'UNKNOWN', 'BLOCKED'])
def test_door_fault_cancels_but_does_not_leave_a_lock(monkeypatch, door):
    h = node(monkeypatch)
    goal = h.accepted_goal()
    h.door_state_callback(String(data=f'{door},confirmed_open=0,inputs_valid=1'))
    h.watchdog_tick()
    assert goal.cancel_calls == 1
    goal.result.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    assert not h.stop_active and not h.entry_enabled
    assert not h.safety_lock_pub.messages and not h.cmd_vel_pub.messages


def test_rejected_goal_does_not_leave_stop_held(monkeypatch):
    h = node(monkeypatch)
    assert h.submit_navigation(0., 1., 'entry')
    goal = Goal()
    goal.accepted = False
    h.nav_client.future.set_result(goal)
    assert not h.stop_active and h.nav_terminal
    h.entry_start_callback(NS(data=True))
    assert h.entry_enabled


def test_waits_for_open_door_then_allows_entry_without_release(monkeypatch):
    h = node(monkeypatch)
    h.entry_enabled = False
    h.door_state_callback(String(data='CLOSED,confirmed_open=0,inputs_valid=1'))
    h.entry_start_callback(NS(data=True))
    assert h.entry_enabled and not h.stop_active
    assert not h.submit_navigation(0., 1., 'entry')
    h.fresh()  # New confirmed-open observation, not a release command.
    assert h.submit_navigation(0., 1., 'entry')
    assert not h.cmd_vel_pub.messages
    assert not any(m.data for m in h.safety_lock_pub.messages)
