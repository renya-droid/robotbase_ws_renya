"""Yielding owns cancellation and zero velocity; it cannot clear emergency stops."""
from concurrent.futures import Future
from types import SimpleNamespace as NS
import pytest
from action_msgs.msg import GoalStatus
from test_motion_watchdog import Harness
from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink


def node(monkeypatch):
    h=Harness(monkeypatch);h.bank_enabled=True;h.bank_stage='APPROACH';h.bank_selected=1
    h.bank_yield_started=None;h.bank_clear_since=None;h.bank_started=h.now;h.bank_wait_timeout=90.
    h.entry_enabled=False;h.manual_goal_yaw=None;h.exiting_person_clear_time_sec=2.
    h.bank_selector=NS(available=lambda *args:True,elevators={1:dict(approach=[0.,-2.,0.])})
    h.bank_approach_open_confirmed=True
    h.bank_approach_authorized=ElevatorBankLink.bank_approach_authorized.__get__(h)
    h.occupied=True;h.quiet=True;h.lift_nav_status_seen=True;h.lift_foreign_active_ids=set()
    h.bank_dynamic_doorway_occupied=lambda:h.occupied
    h.bank_pause_approach=ElevatorBankLink.bank_pause_approach.__get__(h)
    h.lift_body_stopped=lambda *args:h.quiet
    return h


def test_clear_corridor_and_quiet_are_required_before_resume(monkeypatch):
    h=node(monkeypatch);h.bank_pause_approach();ElevatorBankLink.bank_tick(h)
    assert h.bank_stage=='YIELD_WAIT' and h.safety_lock_pub.messages[-1].data
    h.occupied=False;h.quiet=False;h.now+=1.;h.fresh();ElevatorBankLink.bank_tick(h)
    assert h.bank_stage=='YIELD_WAIT' and not h.nav_client.sent
    h.quiet=True;ElevatorBankLink.bank_tick(h)
    h.now+=1.;h.fresh();ElevatorBankLink.bank_tick(h);assert not h.nav_client.sent
    h.now+=1.1;h.fresh();ElevatorBankLink.bank_tick(h)
    assert h.bank_stage=='APPROACH' and h.nav_client.sent
    assert h.safety_lock_pub.messages[-1].data is False


@pytest.mark.parametrize('wait_timeout', [0., 90.])
def test_unresolved_goal_never_releases_lock_and_times_out(monkeypatch, wait_timeout):
    h=node(monkeypatch);h.nav_pending=True;h.nav_terminal=False;h.nav_request_at=h.now
    h.bank_wait_timeout=wait_timeout
    h.bank_pause_approach();h.occupied=False
    h.now+=1.;h.fresh();ElevatorBankLink.bank_tick(h)
    assert h.bank_stage=='YIELD_CANCEL' and h.safety_lock_pub.messages[-1].data
    h.now+=4.;h.fresh();ElevatorBankLink.bank_tick(h)
    assert h.stop_active and h.stop_reason=='BANK_YIELD_CANCEL_TIMEOUT'
    assert all(m.data for m in h.safety_lock_pub.messages)


@pytest.mark.parametrize('owned',[True,False])
def test_only_our_yield_cancel_is_a_normal_terminal_result(monkeypatch,owned):
    h=node(monkeypatch);h.bank_stage='YIELD_CANCEL' if owned else 'APPROACH'
    h.operation_phase='BANK_YIELDING' if owned else 'BANK_APPROACH';h.cancel_state='REQUESTED'
    future=Future();future.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    result=h.consume_navigation_result(future,h.nav_token)
    assert (result is not None)==owned
    assert h.stop_active is (not owned)


def test_operator_stop_cannot_be_auto_resumed(monkeypatch):
    h=node(monkeypatch);h.bank_pause_approach();h.request_motion_stop('MANUAL_STOP')
    h.occupied=False;h.now+=4.;h.fresh();ElevatorBankLink.bank_tick(h)
    assert h.stop_active and not h.nav_client.sent
    assert all(m.data for m in h.safety_lock_pub.messages)


def test_doorway_guard_uses_scan_returns_and_ignores_known_walls():
    h=NS(robot_x=-2.,robot_y=0.,robot_yaw=0.,exiting_person_min_points=6,
        world_to_elevator_local=lambda x,y:(y,x),is_near_wall_on_static_map=lambda *args:False,
        latest_scan=NS(ranges=[2.8]*6,range_min=.1,range_max=10.,angle_min=0.,angle_increment=.0001))
    assert ElevatorBankLink.bank_dynamic_doorway_occupied(h)
    h.latest_scan.ranges=[2.8]*5;assert not ElevatorBankLink.bank_dynamic_doorway_occupied(h)
    h.latest_scan.ranges=[2.8]*6;h.is_near_wall_on_static_map=lambda *args:True
    assert not ElevatorBankLink.bank_dynamic_doorway_occupied(h)


def test_foreign_navigation_goal_prevents_auto_resume(monkeypatch):
    h=node(monkeypatch);h.bank_pause_approach();h.occupied=False
    h.lift_foreign_active_ids={'another-owner'}
    ElevatorBankLink.bank_tick(h);h.now+=3.;h.fresh();ElevatorBankLink.bank_tick(h)
    assert h.bank_stage=='YIELD_WAIT' and not h.nav_client.sent
    assert all(m.data for m in h.safety_lock_pub.messages)


def test_yield_can_resume_outside_after_door_closes_if_corridor_is_clear(monkeypatch):
    from std_msgs.msg import String
    h=node(monkeypatch);h.bank_pause_approach();h.occupied=False
    h.door_state_callback(String(data='CLOSED,confirmed_open=0,inputs_valid=1'))
    ElevatorBankLink.bank_tick(h)
    h.now+=2.1;h.fresh()
    h.door_state_callback(String(data='CLOSED,confirmed_open=0,inputs_valid=1'))
    ElevatorBankLink.bank_tick(h)
    assert h.bank_stage=='APPROACH' and len(h.nav_client.sent)==1
    assert not h.entry_enabled


def test_door_beyond_approach_goal_is_excluded_but_corridor_obstacle_is_kept(monkeypatch):
    h=node(monkeypatch)
    h.bank_point_blocks_approach=ElevatorBankLink.bank_point_blocks_approach.__get__(h)
    h.is_near_wall_on_static_map=lambda *args:False
    h.exiting_person_min_points=6
    h.robot_y=-2.
    h.bank_selector.elevators[1]['approach']=[0.,-1.4,0.]
    h.latest_scan=NS(ranges=[2.]*6,range_min=.1,range_max=10.,
                     angle_min=1.5707963267948966,angle_increment=.0001)
    assert not ElevatorBankLink.bank_dynamic_doorway_occupied(h)
    h.latest_scan.ranges=[.9]*6  # Returns in front of the robot near its endpoint.
    assert ElevatorBankLink.bank_dynamic_doorway_occupied(h)


def test_zero_wait_timeout_keeps_yielding_without_clearing_an_obstacle(monkeypatch):
    h=node(monkeypatch);h.bank_wait_timeout=0.
    h.bank_pause_approach()
    h.now+=1800.;h.fresh()
    ElevatorBankLink.bank_tick(h)
    assert not h.stop_active and h.bank_stage=='YIELD_WAIT'
    assert not h.nav_client.sent
