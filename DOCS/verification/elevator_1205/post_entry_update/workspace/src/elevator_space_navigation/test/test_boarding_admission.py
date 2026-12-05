"""Boarding skips use fresh CLOSED -> OPEN evidence; no ROS nodes are started."""
from concurrent.futures import Future
from types import SimpleNamespace as NS
import json

import pytest
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from elevator_space_navigation.boarding_admission import (
    AREA_DEFAULTS, area_gate_reasons, validate_boarding_settings,
)
from elevator_space_navigation.comparison import StableSelection
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_motion_watchdog import Harness


class BoardingHarness(Harness):
    main_loop = ElevatorEntryMapDiff.main_loop
    research_decision = lambda *args, **kwargs: None
    announce = lambda *args: None

    def __init__(self, monkeypatch):
        super().__init__(monkeypatch)
        self.boarding_skip_enabled = True
        self.boarding_skip_timeout_sec = 180.
        self.reset_boarding_admission()
        self.selection_stability = StableSelection(2)
        self.bank_tick = self.maybe_start_on_closed_door = lambda: None
        self.arrival_map_stage = None
        self.elevator_geometry_valid = True
        self.request_costmap_profile = lambda *args: True
        self.observation_guard_enabled = False
        self.entry_path_retry_due = None
        self.lift_pending_entry = None
        self.should_wait_for_open_door = self.should_wait_for_exiting_person = lambda: False
        self.get_dynamic_obstacles = lambda: ([], [])
        self.evaluations = 0
        self.find_best_goal = self.evaluate
        self.plans = []
        self.check_path_then_send_goal = lambda x, y: self.plans.append((x, y))
        self.manual_goal_yaw = None
        self.lift_cycle_enabled = False

    def evaluate(self, *_):
        self.evaluations += 1
        self.area_stats = dict(total_count=100, danger_rate=95., unknown_rate=0.)
        self.entry_area_rejection = area_gate_reasons(self.area_stats)
        return None


def door(h, state, stamp=None, valid=True, confirmed=True):
    stamp = h.now if stamp is None else stamp
    h.door_state_callback(String(data=(
        f'{state},inputs_valid={int(valid)},confirmed_open={int(confirmed and state == "OPEN")},'
        f'confirmed_closed={int(confirmed and state == "CLOSED")},'
        f'scan_stamp_ros={stamp},pose_stamp_ros={stamp}')))


def advance(h, seconds=.2):
    h.now += seconds
    h.fresh()


def test_crowding_skips_current_open_and_new_cycle_reselects(monkeypatch):
    h = BoardingHarness(monkeypatch)
    h.current_goal_x, h.current_goal_y, h.manual_goal_yaw = 9., 9., 1.
    h.lift_pending_entry = None
    h.main_loop()
    assert h.operation_phase == 'WAIT_SKIP_CLOSE'
    assert h.boarding_skip_reason == 'DANGER_AREA_LIMIT / DANGER_UNKNOWN_AREA_LIMIT'
    assert h.boarding_skip_count == 1 and h.evaluations == 1
    assert h.current_goal_x is h.current_goal_y is h.manual_goal_yaw is None
    for _ in range(3):
        advance(h); door(h, 'OPEN'); h.main_loop()
    assert h.evaluations == 1 and not h.plans and not h.nav_client.sent
    assert not h.submit_navigation(0., 1., 'entry')
    advance(h); door(h, 'CLOSED')
    assert h.operation_phase == 'WAIT_SKIP_OPEN'  # Observed in callback, not just timer.
    advance(h); door(h, 'OPEN'); h.main_loop()
    assert h.operation_phase == 'WAIT_INITIAL_OPEN' and not h.plans
    assert h.door_initial_open_confirmed_at is None and h.area_stats is None
    h.selection_stability = None
    def clear(*_):
        h.evaluations += 1
        h.entry_area_rejection = []
        h.area_stats = dict(total_count=10, danger_rate=0., unknown_rate=0.)
        return (0., 1., 10.)
    h.find_best_goal = clear
    h.main_loop()
    assert h.evaluations == 2 and h.plans == [(0., 1.)]
    assert not h.stop_active and not h.operation_finished


@pytest.mark.parametrize('state,valid,confirmed,stamp', [
    ('BLOCKED', True, True, 100.2), ('UNKNOWN', True, True, 100.2),
    ('CLOSED', False, True, 100.2), ('CLOSED', True, False, 100.2),
    ('CLOSED', True, True, 100.), ('CLOSED', True, True, 101.),
])
def test_invalid_or_old_closed_does_not_arm_retry(monkeypatch, state, valid, confirmed, stamp):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    advance(h); door(h, state, valid=valid, confirmed=confirmed, stamp=stamp)
    assert h.operation_phase == 'WAIT_SKIP_CLOSE'
    advance(h); door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_CLOSE'


def test_open_needs_newer_evidence_than_closed_and_live_door(monkeypatch):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    advance(h); door(h, 'CLOSED'); closed_stamp = h.now
    advance(h); door(h, 'OPEN', stamp=closed_stamp); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_OPEN'
    door(h, 'OPEN'); h.last_door_state_time = h.now - 2.
    h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_OPEN'
    advance(h); door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_INITIAL_OPEN'


def test_delayed_door_cycle_cannot_resume_even_with_fresh_local_inputs(monkeypatch):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    advance(h, 10.)
    door(h, 'CLOSED', stamp=100.2)
    assert h.inputs_valid() and h.operation_phase == 'WAIT_SKIP_CLOSE'
    advance(h); door(h, 'OPEN', stamp=100.4); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_CLOSE' and not h.plans
    advance(h); door(h, 'CLOSED')
    advance(h); door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_INITIAL_OPEN'


def test_delayed_open_after_valid_close_is_ignored(monkeypatch):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    advance(h); door(h, 'CLOSED')
    advance(h, 10.); door(h, 'OPEN', stamp=100.4); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_OPEN'
    door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_INITIAL_OPEN'


@pytest.mark.parametrize('key', ['scan', 'pose'])
def test_door_evidence_uses_each_configured_sensor_age_limit(monkeypatch, key):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    h.input_trackers[key].stamp_timeout = .1
    advance(h, 1.)
    door(h, 'CLOSED', stamp=h.now)
    h.operation_phase = 'WAIT_SKIP_CLOSE'
    setattr(h, 'last_door_' + key + '_stamp', h.now - .2)
    h.observe_boarding_skip_door()
    assert h.operation_phase == 'WAIT_SKIP_CLOSE'
    setattr(h, 'last_door_' + key + '_stamp', h.now)
    h.observe_boarding_skip_door()
    assert h.operation_phase == 'WAIT_SKIP_OPEN'


def test_reset_replaces_cached_markers_and_metrics_with_invalidation(monkeypatch):
    h = BoardingHarness(monkeypatch)
    h.area_stats = {'danger_rate': 75.}
    h.candidate_diagnostics = {'area_stats': h.area_stats, 'valid': True}
    h.reset_callback(String())
    assert h.area_stats is None and h.candidate_diagnostics['valid'] is False
    assert h.candidate_diagnostics['area_stats'] is None
    assert h.candidate_diagnostics['cells'] == []
    assert h.candidate_diagnostics['invalidation_reason'] == 'RESET'
    assert h.marker_pub.messages[-1].markers[0].action == Marker.DELETEALL
    assert json.loads(h.candidate_diagnostics_pub.messages[-1].data) == h.candidate_diagnostics


def test_resume_keeps_imu_body_stop_admission(monkeypatch):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    advance(h); door(h, 'CLOSED')
    advance(h); door(h, 'OPEN')
    h.lift_cycle_enabled = True; h.lift_start_ready = lambda: False
    h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_OPEN'
    h.lift_start_ready = lambda: True
    h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_INITIAL_OPEN'


def test_zero_skip_timeout_keeps_waiting_for_late_next_car(monkeypatch):
    h = BoardingHarness(monkeypatch); h.boarding_skip_timeout_sec = 0.
    h.skip_boarding('NO_VALID_CANDIDATE')
    advance(h, 1800.); door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_SKIP_CLOSE' and not h.stop_active and not h.operation_finished
    advance(h); door(h, 'CLOSED'); h.boarding_wait_tick()
    advance(h, 1800.); door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.operation_phase == 'WAIT_INITIAL_OPEN' and not h.stop_active


@pytest.mark.parametrize('fault', ['timeout', 'stale', 'outside', 'stop_route'])
def test_wait_faults_stop_without_auto_resume(monkeypatch, fault):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    if fault == 'timeout':
        advance(h, 180.)
    elif fault == 'stale':
        h.now += 2.
    elif fault == 'outside':
        h.robot_y = 1.
    else:
        h.stop_route.verified = False
    h.boarding_wait_tick()
    assert h.stop_active and not h.entry_enabled
    advance(h); door(h, 'CLOSED'); advance(h); door(h, 'OPEN'); h.boarding_wait_tick()
    assert h.stop_active and not h.nav_client.sent


def test_operator_stop_cannot_be_released_by_next_cycle(monkeypatch):
    h = BoardingHarness(monkeypatch); h.skip_boarding('NO_VALID_CANDIDATE')
    h.request_motion_stop('MANUAL_STOP')
    advance(h); door(h, 'CLOSED'); advance(h); door(h, 'OPEN'); h.main_loop()
    assert h.stop_active and h.stop_reason == 'MANUAL_STOP' and not h.plans


@pytest.mark.parametrize('failure', ['empty', 'curved', 'rejected', 'occupied', 'no_path'])
def test_path_failure_skips_and_invalidates_old_callbacks(monkeypatch, failure):
    h = BoardingHarness(monkeypatch); h.path_checking = True
    epoch = h.motion_epoch
    future = Future()
    if failure == 'rejected':
        future.set_result(NS(accepted=False))
        ElevatorEntryMapDiff.path_goal_response_callback(h, future, 0., 1., epoch=epoch)
    else:
        path = NS(poses=[] if failure == 'empty' else [NS()])
        code = (ComputePathToPose.Result.GOAL_OCCUPIED if failure == 'occupied'
                else ComputePathToPose.Result.NO_VALID_PATH if failure == 'no_path' else 0)
        future.set_result(NS(status=GoalStatus.STATUS_ABORTED if code else GoalStatus.STATUS_SUCCEEDED,
                             result=NS(path=path, error_code=code)))
        h.is_path_too_curved = lambda *_: failure == 'curved'
        ElevatorEntryMapDiff.path_result_callback(h, future, 0., 1., epoch=epoch)
    assert h.operation_phase == 'WAIT_SKIP_CLOSE' and not h.path_checking
    assert h.motion_epoch > epoch and not h.operation_finished and not h.nav_client.sent
    # An unresolved old future must not even be read.
    ElevatorEntryMapDiff.path_result_callback(h, Future(), 9., 9., epoch=epoch)
    assert h.operation_phase == 'WAIT_SKIP_CLOSE'


def test_tf_planner_error_still_stops(monkeypatch):
    h = BoardingHarness(monkeypatch); h.path_checking = True
    f = Future(); f.set_result(NS(status=GoalStatus.STATUS_ABORTED,
                                  result=NS(error_code=ComputePathToPose.Result.TF_ERROR)))
    ElevatorEntryMapDiff.path_result_callback(h, f, 0., 1., epoch=h.motion_epoch)
    assert h.stop_active and h.stop_reason.startswith('PLANNER_RESULT_EXCEPTION')


def test_active_navigation_cannot_be_relabelled_as_skip(monkeypatch):
    h = BoardingHarness(monkeypatch); h.accepted_goal()
    assert h.skip_boarding('NO_VALID_CANDIDATE')
    assert h.stop_active and h.stop_reason == 'BOARDING_SKIP_NOT_IDLE_OUTSIDE'


@pytest.mark.parametrize('danger,unknown,reasons', [
    (89.9, 0., []), (90., 0., ['DANGER_AREA_LIMIT', 'DANGER_UNKNOWN_AREA_LIMIT']),
    (0., 90., ['UNKNOWN_AREA_LIMIT', 'DANGER_UNKNOWN_AREA_LIMIT']),
    (45., 45., ['DANGER_UNKNOWN_AREA_LIMIT']),
])
def test_area_thresholds_include_boundary(danger, unknown, reasons):
    assert area_gate_reasons(dict(total_count=100, danger_rate=danger, unknown_rate=unknown)) == reasons


@pytest.mark.parametrize('settings', [
    {'entry_max_danger_rate_pct': 0.}, {'entry_max_unknown_rate_pct': 101.},
    {'entry_max_danger_unknown_rate_pct': float('nan')}, {'entry_max_danger_rate_pct': True},
    {'boarding_skip_enabled': 'true'}, {'boarding_skip_timeout_sec': -1.},
    {'boarding_skip_timeout_sec': float('inf')}, {'use_door_open_check': False},
])
def test_invalid_configuration_is_rejected(settings):
    with pytest.raises(ValueError): validate_boarding_settings(settings)


def test_real_candidate_search_uses_configurable_threshold():
    # Ten candidates, six obstacle rejections and four valid places. The gate
    # must decline even though a goal exists, then accept at a higher limit.
    h = NS(use_door_based_elevator=True, elevator_local_x_min=0., elevator_local_x_max=0.,
           elevator_local_y_min=0., elevator_local_y_max=9., grid_step=1., safe_distance=.3,
           static_wall_clearance=.2, exit_path_clearance=.25, footprint_sample_step=.08,
           map_wall_threshold=65., robot_front_length=.3, robot_rear_length=.3,
           robot_left_width=.29, robot_right_width=.29, entry_max_danger_rate_pct=60.)
    h.goal_footprint_yaw = lambda: 0.
    h.elevator_local_to_world = h.world_to_elevator_local = lambda x, y: (x, y)
    h.is_inside_elevator = h.is_robot_footprint_safe = h.is_exit_path_clear = lambda *_: True
    h.is_too_close_to_static_wall = h.is_in_door_front_area = lambda *_: False
    h.is_in_unknown_shadow = h.is_narrow_between_obstacles = lambda *_: False
    h.distance_to_nearest_obstacle = lambda x, y, _: 0. if y < 6 else 1.
    h.print_score_grid = h.publish_score_markers = h.publish_status = lambda *_: None
    h.publish_entry_state = lambda: None
    h.get_clock = lambda: NS(now=lambda: NS(nanoseconds=1000000000))
    h.get_logger = lambda: NS(info=lambda *_: None, warn=lambda *_: None)
    assert ElevatorEntryMapDiff.find_best_goal(h, [], []) is None
    assert h.area_stats['free_count'] == 4 and h.area_stats['danger_rate'] == 60.
    assert h.candidate_diagnostics['area_stats'] == h.area_stats
    assert h.candidate_diagnostics['area_stats'] is not h.area_stats
    h.entry_max_danger_rate_pct = 61.
    assert ElevatorEntryMapDiff.find_best_goal(h, [], []) is not None


def test_skip_can_be_disabled_without_disabling_area_gate(monkeypatch):
    h = BoardingHarness(monkeypatch); h.boarding_skip_enabled = False
    h.main_loop(); h.main_loop()
    assert h.evaluations == 2 and h.operation_phase == 'WAIT_INITIAL_OPEN'
    assert not h.plans and area_gate_reasons(h.area_stats)
