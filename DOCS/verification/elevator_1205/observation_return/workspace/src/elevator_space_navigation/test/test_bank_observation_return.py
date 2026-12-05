"""Verify the outside-only return and fresh-car selection without live Nav2."""
from types import SimpleNamespace as NS

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String

from elevator_space_navigation.elevator_bank import ArrivalSelector
from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
from test_motion_watchdog import Goal, Harness, Nav


class Owner(ElevatorBankLink, Harness):
    def __init__(self, monkeypatch):
        super().__init__(monkeypatch)
        self.setup_bank_observation_return()
        self.bank_return_to_observation_enabled = self.bank_enabled = True
        self.bank_selected = 2
        self.bank_selector = ArrivalSelector([dict(id=2, approach=(0.,-1.4,0.)),
                                              dict(id=3, approach=(0.,-1.4,0.))])
        self.bank_selector.selected = 2
        self.bank_stage = 'READY_TO_BOARD'
        self.robot_y = -3.
        self.lift_times = lambda: (self.now,self.now)
        self.lift_body_stopped = lambda *_:True
        self.reset_lift_body_quiet = lambda:None
        assert self.bank_capture_observation_pose()
        self.robot_y = -1.4
        self.bank_wait_timeout = 0.
        self.bank_arrival_waypoint_file = '/arrival.yaml'
        self.path_client = Nav()
        self.departure_map_ready = lambda: True
        self.lift_foreign_active_ids = set()
        self.request_costmap_profile = lambda _:True
        self.stop_progress_repeat = lambda:None
        self.clear_candidate_evaluation = lambda _:None
        self.boarding_skip_reason = 'NO_VALID_CANDIDATE'
        self.waypoint_cycle_id = 'same-journey'

    def notice(self, closed=False):
        self.door_state_callback(String(data='CLOSED,confirmed_closed=1,inputs_valid=1'
                                        if closed else 'OPEN,confirmed_open=1,inputs_valid=1'))


def start_planning(owner):
    owner.bank_tick()
    assert owner.operation_phase=='BANK_RETURN_WAIT'
    owner.bank_tick()
    assert len(owner.path_client.sent)==1 and not owner.nav_client.sent
    plan = Goal()
    owner.path_client.future.set_result(plan)
    return plan


def plan_result(plan, *, cross=False):
    path=Path()
    path.header.frame_id='map'
    points = [-1.4, .1, -3.] if cross else [-1.4,-2.,-3.]
    for y in points:
        pose=PoseStamped()
        pose.pose.position.y=y
        path.poses.append(pose)
    plan.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED,result=NS(path=path)))


@pytest.mark.parametrize('closed',[False,True])
def test_return_after_skip_or_confirmed_close_and_then_observe_at_original_pose(monkeypatch,closed):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_START' if closed else 'WAIT_SKIP_CLOSE'
    h.notice(closed)
    plan=start_planning(h)
    plan_result(plan)
    assert h.operation_phase=='BANK_RETURNING'
    assert len(h.nav_client.sent)==1
    assert h.nav_client.sent[0].pose.pose.position.y==-3.
    nav=Goal()
    h.nav_client.future.set_result(nav)
    h.watchdog_tick()
    assert not h.stop_active  # The outside return can run with a closed door.
    h.robot_y=-3.
    nav.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED,result=NS(error_code=0)))
    assert h.operation_phase=='BANK_RETURN_STOP'
    h.lift_body_stopped=lambda *_:False
    h.bank_tick()
    assert h.bank_selected==2 and h.operation_phase=='BANK_RETURN_STOP'
    h.lift_body_stopped=lambda *_:True
    h.bank_tick()
    assert h.bank_selected is None and h.operation_phase=='WAIT_ARRIVAL'
    assert h.waypoint_cycle_armed and h.waypoint_cycle_id=='same-journey'
    assert h.bank_snapshot()['observation_returns']==1


def test_rejected_opening_is_ignored_until_a_new_door_cycle(monkeypatch):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_SKIP_CLOSE'
    h.bank_tick()
    selector=h.bank_selector
    opened='OPEN,confirmed_open=1,inputs_valid=1'
    selector.observe(2,opened,100.)
    assert not selector.available(2,100.)
    selector.observe(3,opened,100.)
    selector.selected=None
    assert selector.choose(0.,0.,100.)==3
    selector.observe(2,'BLOCKED,confirmed_open=0,inputs_valid=1',100.1)
    selector.observe(2,opened,100.2)
    assert not selector.available(2,100.2)
    selector.observe(2,'CLOSED,confirmed_closed=1,inputs_valid=1',100.3)
    selector.observe(2,opened,100.4)
    assert selector.available(2,100.4)


def test_unknown_door_while_waiting_is_not_treated_as_confirmed_close(monkeypatch):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_START'
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    h.bank_tick()
    assert h.bank_stage=='READY_TO_BOARD' and not h.path_client.sent


def test_clearing_a_stop_without_a_new_waypoint_request_cannot_start_return(monkeypatch):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_START'
    h.entry_enabled=False
    h.waypoint_cycle_armed=False
    h.notice(True)
    h.bank_tick()
    assert h.bank_stage=='READY_TO_BOARD' and not h.path_client.sent


def test_confirmed_close_after_yield_returns_to_wp10_instead_of_waiting_at_the_door(monkeypatch):
    h=Owner(monkeypatch)
    h.robot_y=-1.8
    h.exiting_yield_stage='WAIT_CLEAR'
    h.operation_phase='YIELD_WAIT_CLEAR'
    h.reset_exiting_yield=lambda: setattr(h,'exiting_yield_stage','IDLE')
    h.notice(False)
    h.bank_tick()
    assert h.operation_phase=='YIELD_WAIT_CLEAR'
    h.notice(True)
    h.bank_tick()
    assert h.exiting_yield_stage=='IDLE' and h.operation_phase=='BANK_RETURN_WAIT'
    assert h.bank_observation_pose[:2]==(0.,-3.)


def test_path_crossing_door_cannot_start_return(monkeypatch):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_SKIP_CLOSE'
    plan_result(start_planning(h),cross=True)
    assert h.operation_phase=='BANK_RETURN_WAIT'
    assert not h.nav_client.sent


@pytest.mark.parametrize('event',['stop','reset','wrong_goal','expired'])
def test_stale_or_unowned_plan_cannot_start_return(monkeypatch,event):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_SKIP_CLOSE'
    plan=start_planning(h)
    if event=='stop':
        h.request_motion_stop('MANUAL_STOP')
    elif event=='reset':
        h.motion_epoch+=1
        h.operation_phase='WAIT_START'
    elif event=='wrong_goal':
        assert not h.submit_navigation(3.,-3.,'bank_return')
    else:
        h.now+=4.
    if event!='wrong_goal':
        plan_result(plan)
    assert not h.nav_client.sent


def test_return_started_with_closed_door_stops_if_replan_moves_toward_cabin(monkeypatch):
    h=Owner(monkeypatch)
    h.operation_phase='WAIT_START'
    h.notice(True)
    plan_result(start_planning(h))
    nav=Goal()
    h.nav_client.future.set_result(nav)
    h.robot_y=-.2
    h.watchdog_tick()
    assert h.stop_reason=='BANK_RETURN_LEFT_OUTSIDE' and nav.cancel_calls==1
