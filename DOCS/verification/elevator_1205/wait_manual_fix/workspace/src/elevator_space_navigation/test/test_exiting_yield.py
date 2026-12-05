"""Approach scans and actual action ownership with fake Nav2 endpoints only."""
from concurrent.futures import Future
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from std_msgs.msg import String

from elevator_space_navigation.exiting_yield import (DEFAULTS, DoorApproach, clusters,
    reverse_samples, reverse_observed_free, straight_samples, straight_observed_free, validate_yield_settings)
from elevator_space_navigation.exiting_yield_ros import ExitingYieldLink
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.observation import ScanEvidence
from test_motion_watchdog import Harness, Nav, Goal, message


def cloud(depth, lateral=0., count=7):
    return np.array([(lateral+x, depth) for x in np.linspace(-.08, .08, count)])


def test_approach_requires_multiple_new_scans_in_cabin_toward_door():
    detector = DoorApproach()
    results = [detector.observe(cloud(1.-i*.05), 100.+i*.1, (0., -1., 0.)) for i in range(7)]
    assert not any(r is not None for r in results[:5])
    assert results[-1]['approach_m'] == pytest.approx(.3)
    assert results[-1]['samples'] == 7


@pytest.mark.parametrize('kind', ['static', 'lateral', 'away', 'door_slab', 'outside',
                                  'few_points', 'duplicate', 'robot_translation', 'robot_rotation'])
def test_stationary_sideways_away_door_or_robot_motion_does_not_trigger(kind):
    d = DoorApproach()
    for i in range(10):
        depth, lateral, count, stamp, pose = 1.-i*.05, 0., 7, 100.+i*.1, (0., -1., 0.)
        if kind == 'static': depth = .6
        if kind == 'lateral': depth, lateral = .6, -.4+i*.07
        if kind == 'away': depth = .3+i*.05
        if kind == 'door_slab': depth = .05-i*.01
        if kind == 'outside': depth = -.2-i*.05
        if kind == 'few_points': count = 2
        if kind == 'duplicate': stamp = 100.
        if kind == 'robot_translation': pose = (i*.08, -1., 0.)
        if kind == 'robot_rotation': pose = (0., -1., i*.08)
        assert d.observe(cloud(depth, lateral, count), stamp, pose) is None


def test_distinct_clusters_are_not_averaged_into_a_false_approach():
    d = DoorApproach()
    for i in range(10):
        points = np.vstack([cloud(.35, -.4), cloud(1.1, .4)])
        if i > 3: points = cloud(.35, -.4)
        assert d.observe(points, 100.+i*.1, (0., -1., 0.)) is None
    assert len(clusters(np.vstack([cloud(.4, -.4), cloud(.8, .4)]), 4)) == 2


def test_gap_and_missing_cluster_discard_history():
    for gap in (True, False):
        d = DoorApproach()
        for i in range(4):
            assert d.observe(cloud(1.-i*.05), 100.+i*.1, (0., -1., 0.)) is None
        if not gap: d.observe([], 100.4, (0., -1., 0.))
        assert d.observe(cloud(.5), 101. if gap else 100.5, (0., -1., 0.)) is None


def evidence(ranges=None, frame='body'):
    scan = NS(ranges=[3.]*1441 if ranges is None else ranges, angle_min=-math.pi,
              angle_increment=2*math.pi/1440, range_min=.02, range_max=10.,
              time_increment=0., header=NS(frame_id=frame, stamp=Time(sec=100)))
    return ScanEvidence(scan, (0., 0., 0.), min_valid=3, min_fraction=0.)


@pytest.mark.parametrize('condition', ['free', 'rear_nan', 'rear_inf', 'hit', 'foot_hit', 'narrow_fov'])
def test_reverse_corridor_requires_positive_ray_evidence_and_no_foot_obstacle(condition):
    dims = (.3, .3, .34, .34)
    samples = reverse_samples(*dims, .4, .15)
    upper = evidence()
    if condition in ('rear_nan', 'rear_inf', 'hit'):
        value = {'rear_nan': float('nan'), 'rear_inf': float('inf'), 'hit': .55}[condition]
        values = [3.]*1441
        values[:361] = [value]*361
        values[1080:] = [value]*361
        upper = evidence(values)
    if condition == 'narrow_fov':
        upper.scan.angle_min = -math.pi/2
        upper.scan.angle_increment = math.pi/1440
        upper = ScanEvidence(upper.scan, (0., 0., 0.))
    sensors = [upper]
    if condition == 'foot_hit':
        low = [3.]*1441; low[0] = .55
        sensors.append(evidence(low))
    assert reverse_observed_free(sensors, samples, dims, .4, .15) is (condition == 'free')


class Owner(ExitingYieldLink, LiftCycleLink, Harness):
    pass


def owner(monkeypatch):
    h = Owner(monkeypatch)
    for k, v in DEFAULTS.items(): setattr(h, k, v)
    h.exiting_yield_enabled = True
    h.exiting_approach = DoorApproach()
    h.reset_exiting_yield()
    h.exiting_behavior_poll = lambda _: None
    h.exiting_behavior_axes_match = lambda: True
    h.exiting_foreign_backup_ids = h.lift_foreign_active_ids = set()
    h.exiting_foreign_return_ids = set()
    h.exiting_backup_client = Nav()
    h.lift_times = lambda: (h.now, h.now)
    h.quiet = True
    h.lift_body_stopped = lambda *a: h.quiet
    h.lift_body_received = h.lift_body_stamp = h.now
    h.lift_imu_readiness = NS(ready=lambda *a: True)
    h.reset_lift_body_quiet = lambda: setattr(h, 'quiet', False)
    h.operation_phase = 'WAIT_INITIAL_OPEN'
    h.elevator_geometry_valid = True
    h.robot_yaw = math.pi/2
    h.scene = dict(points=cloud(1.), rear_free=True)
    h.exiting_yield_scene = lambda *a: ([], h.scene['points'])
    h.exiting_yield_corridor = lambda *a: h.scene['rear_free']
    h.latest_scan = message(h.now)
    h.lift_body_received = h.lift_body_stamp = h.now
    return h


def tick(h, points=None, door='OPEN', delta=.1):
    h.now += delta
    h.fresh()
    if h.lift_body_received is not None:
        h.lift_body_received = h.lift_body_stamp = h.now
    h.latest_scan = message(h.now)
    if points is not None: h.scene['points'] = points
    h.door_state_callback(String(data=f'{door},confirmed_open={int(door=="OPEN")},inputs_valid=1'))
    h.watchdog_tick()


def approach(h):
    for i in range(7): tick(h, cloud(1.-i*.05))


def test_outside_approach_submits_only_bounded_backup_and_invalidates_old_entry_plan(monkeypatch):
    h = owner(monkeypatch)
    epoch = h.motion_epoch
    h.path_checking = True
    approach(h)
    assert not h.stop_active
    assert h.exiting_yield_stage == 'BACKING' and h.operation_phase == 'YIELD_BACKING'
    assert h.motion_epoch == epoch+1 and not h.path_checking
    assert not h.nav_client.sent and len(h.exiting_backup_client.sent) == 1
    goal = h.exiting_backup_client.sent[0]
    assert goal.target.x == -.4 and goal.speed == pytest.approx(.08)
    assert goal.time_allowance.sec == 7
    ElevatorEntryMapDiff.path_result_callback(h, None, 0., 0., epoch=epoch)
    assert not h.nav_client.sent
    assert not h.submit_navigation(0., 1., 'entry')
    assert h.navigation_unresolved()


@pytest.mark.parametrize('rear_free', [True, False])
def test_diagonal_approach_requests_backup_only_when_rear_is_proven_free(monkeypatch, rear_free):
    h = owner(monkeypatch)
    h.scene['rear_free'] = rear_free
    for i in range(8): tick(h, cloud(1.-i*.05, lateral=.4-i*.035))
    assert h.exiting_yield_used
    assert len(h.exiting_backup_client.sent) == int(rear_free)
    assert h.exiting_yield_stage == ('BACKING' if rear_free else 'WAIT_CLEAR')
    assert not h.nav_client.sent


def test_stationary_wait_clear_has_no_wait_time_limit(monkeypatch):
    h=owner(monkeypatch);h.scene['rear_free']=False
    approach(h)
    assert h.exiting_yield_stage=='WAIT_CLEAR'
    tick(h,cloud(.6),delta=1800.)
    assert not h.stop_active and h.exiting_yield_stage=='WAIT_CLEAR'
    assert not h.nav_client.sent and not h.exiting_backup_client.sent


def test_return_motion_budget_starts_after_the_unlimited_wait(monkeypatch):
    h=owner(monkeypatch);h.scene['rear_free']=False;approach(h)
    h.exiting_yield_started=h.now-1800.
    h.exiting_yield_stage,h.operation_phase='RETURNING','YIELD_RETURNING'
    h.exiting_yield_return_started=h.now
    h.monitor_exiting_return=lambda *args:None
    tick(h,delta=.1)
    assert not h.stop_active
    tick(h,delta=61.)
    assert h.stop_active and h.stop_reason=='YIELD_WAIT_TIMEOUT'


@pytest.mark.parametrize('blocker', ['rear_unknown', 'map_wall', 'heading', 'behavior_axes',
                                   'server', 'foreign_nav', 'foreign_backup'])
def test_unsafe_reverse_stays_stationary(monkeypatch, blocker):
    h = owner(monkeypatch)
    if blocker in ('rear_unknown', 'map_wall'): h.scene['rear_free'] = False
    if blocker == 'heading': h.robot_yaw = 0.
    if blocker == 'behavior_axes': h.exiting_behavior_axes_match = lambda: False
    if blocker == 'server': h.exiting_backup_client.server_is_ready = lambda: False
    if blocker == 'foreign_nav': h.lift_foreign_active_ids = {'foreign'}
    if blocker == 'foreign_backup': h.exiting_foreign_backup_ids = {b'foreign'}
    approach(h)
    assert not h.exiting_backup_client.sent and not h.nav_client.sent
    assert h.exiting_yield_stage == 'WAIT_CLEAR'
    assert h.exiting_yield_used and not h.exiting_yield_admission_ready()


@pytest.mark.parametrize('condition', ['inside', 'straddling', 'moving', 'entering', 'inactive', 'stopped'])
def test_backup_is_only_before_entry_while_stationary_outside(monkeypatch, condition):
    h = owner(monkeypatch)
    if condition in ('inside', 'straddling'): h.doorway_region = lambda: condition.upper()
    if condition == 'moving': h.quiet = False
    if condition == 'entering': h.operation_phase = 'ENTERING'
    if condition == 'inactive': h.entry_enabled = False
    if condition == 'stopped': h.stop_active = True
    approach(h)
    assert not h.exiting_backup_client.sent and not h.nav_client.sent


def test_after_backup_requires_new_body_stop_and_clear_hold_then_replans(monkeypatch):
    h = owner(monkeypatch); approach(h)
    goal = Goal(); h.exiting_backup_client.future.set_result(goal)
    goal.result.set_result(NS(status=4, result=NS(error_code=0)))
    assert h.exiting_yield_stage == 'WAIT_CLEAR' and not h.navigation_unresolved() and not h.quiet
    for _ in range(25): tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'YIELD_WAIT_CLEAR'
    h.quiet = True
    for _ in range(25): tick(h, cloud(.5))
    assert h.operation_phase == 'YIELD_WAIT_CLEAR'
    for _ in range(15): tick(h, np.empty((0, 2)))
    tick(h, np.empty((0, 2)), door='UNKNOWN')
    for _ in range(15): tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'YIELD_WAIT_CLEAR'
    for _ in range(10): tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'WAIT_INITIAL_OPEN' and h.exiting_yield_admission_ready()
    assert h.door_initial_open_confirmed_at is None
    approach(h)
    assert len(h.exiting_backup_client.sent) == 1  # Never back repeatedly into a wall.


@pytest.mark.parametrize('fault', ['rear_obstacle', 'scan_loss', 'left_outside', 'forward',
                                 'lateral', 'rotation', 'timeout', 'manual', 'stop_route', 'odom', 'imu',
                                 'geometry', 'owner', 'phase'])
def test_backup_faults_latch_stop_and_cancel_owned_action(monkeypatch, fault):
    h = owner(monkeypatch); approach(h)
    goal = Goal(); h.exiting_backup_client.future.set_result(goal)
    if fault == 'rear_obstacle': h.scene['rear_free'] = False
    if fault == 'scan_loss': h.exiting_yield_scene = lambda *a: (_ for _ in ()).throw(ValueError('YIELD_SCAN_STALE'))
    if fault == 'left_outside': h.doorway_region = lambda: 'STRADDLING'
    if fault == 'forward': h.robot_y += .1
    if fault == 'lateral': h.robot_x += .15
    if fault == 'rotation': h.robot_yaw += .2
    if fault == 'timeout': h.now += 9.
    if fault == 'manual': h.request_motion_stop('MANUAL_STOP')
    if fault == 'stop_route': h.stop_route.verified = False
    if fault == 'odom':
        h.lift_body_received = h.lift_body_stamp = None
    if fault == 'imu': h.lift_imu_readiness.ready = lambda *a: False
    if fault == 'geometry': h.elevator_geometry_valid = False
    if fault == 'owner': h.entry_enabled = False
    if fault == 'phase': h.operation_phase = 'WAIT_INITIAL_OPEN'
    tick(h, cloud(.5), door='BLOCKED')
    assert h.stop_active and goal.cancel_calls == 1
    assert h.safety_lock_pub.messages[-1].data is True
    assert all(getattr(v, k) == 0. for v in (h.cmd_vel_pub.messages[-1].linear,
                                          h.cmd_vel_pub.messages[-1].angular) for k in ('x', 'y', 'z'))


def test_pending_acceptance_after_stop_is_cancelled_and_cannot_resume(monkeypatch):
    h = owner(monkeypatch); approach(h)
    h.request_motion_stop('MANUAL_STOP')
    goal = Goal(); h.exiting_backup_client.future.set_result(goal)
    assert goal.cancel_calls == 1
    goal.result.set_result(NS(status=5, result=NS(error_code=0)))
    assert not h.navigation_unresolved() and h.stop_active
    for _ in range(25): tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'STOP_LATCHED' and len(h.exiting_backup_client.sent) == 1


def test_blocked_door_during_outside_backup_is_not_misread_as_inside_exit(monkeypatch):
    h = owner(monkeypatch); approach(h)
    goal = Goal(); h.exiting_backup_client.future.set_result(goal)
    for _ in range(5): tick(h, cloud(.5), door='BLOCKED')
    assert not h.stop_active and h.operation_phase == 'YIELD_BACKING'
    assert not h.nav_client.sent and goal.cancel_calls == 0


@pytest.mark.parametrize('changes', [dict(exiting_yield_enabled=1), dict(exiting_yield_distance_m=2.),
    dict(exiting_yield_speed_mps=.5), dict(exiting_yield_clearance_m=.01),
    dict(exiting_yield_min_points=True), dict(exiting_yield_confirm_sec=float('nan')),
    dict(exiting_yield_enabled=True, stop_latching_enabled=False),
    dict(exiting_yield_return_to_wait=1), dict(exiting_yield_return_to_wait=True),
    dict(exiting_yield_return_position_tolerance_m=.3),
    dict(exiting_yield_return_yaw_tolerance_rad=float('nan'))])
def test_invalid_yield_configuration_is_rejected(changes):
    with pytest.raises(ValueError): validate_yield_settings(dict(DEFAULTS, **changes))


def test_rear_static_map_wall_vetoes_a_fully_observed_corridor(monkeypatch):
    h = owner(monkeypatch)
    h.robot_x = h.robot_y = h.robot_yaw = 0.
    h.is_wall_like_on_static_map = lambda x, y, radius: x < -.6
    assert not ExitingYieldLink.exiting_yield_corridor(h, [evidence()], .4)
    h.is_wall_like_on_static_map = lambda *a, **k: False
    assert ExitingYieldLink.exiting_yield_corridor(h, [evidence()], .4)


@pytest.mark.parametrize('bad', ['stale', 'missing', 'tf', 'tf_tilt', 'tf_old', 'quality'])
def test_real_scan_adapter_rejects_stale_missing_frame_and_invalid_evidence(monkeypatch, bad):
    h = owner(monkeypatch)
    scan = evidence().scan
    h.motion_base_frame = 'body'
    if bad == 'stale':
        with pytest.raises(ValueError, match='STALE'):
            h.exiting_scan_evidence(scan, 99., 100., 100.)
    elif bad == 'missing':
        with pytest.raises(ValueError, match='MISSING'):
            h.exiting_scan_evidence(None, None, 100., 100.)
    elif bad == 'quality':
        scan.ranges = [float('nan')]*1441
        assert h.exiting_scan_evidence(scan, 100., 100., 100.).reason == 'SCAN_ALL_NAN'
    else:
        scan.header.frame_id = 'laser'
        tf = NS(header=NS(stamp=Time(sec=100)), transform=NS(
            translation=NS(x=.196, y=0., z=.2), rotation=NS(x=0., y=0., z=0., w=1.)))
        if bad == 'tf': h.exiting_yield_tf = NS(lookup_transform=lambda *a: (_ for _ in ()).throw(ValueError()))
        else:
            if bad == 'tf_tilt': tf.transform.rotation.x = .2
            if bad == 'tf_old': tf.header.stamp.sec = 99
            h.exiting_yield_tf = NS(lookup_transform=lambda *a: tf)
        with pytest.raises(ValueError, match='TF'):
            h.exiting_scan_evidence(scan, 100., 100., 100.)


def test_actual_sensor_transform_is_applied_not_assumed_to_be_at_robot_center(monkeypatch):
    h = owner(monkeypatch); h.motion_base_frame = 'body'
    scan = evidence(frame='laser').scan
    tf = NS(header=NS(stamp=Time()), transform=NS(
        translation=NS(x=.196, y=0., z=.2), rotation=NS(x=0., y=0., z=0., w=1.)))
    h.exiting_yield_tf = NS(lookup_transform=lambda *a: tf)
    result = h.exiting_scan_evidence(scan, 100., 100., 100.)
    assert result.origin == pytest.approx((.196, 0., 0.))


@pytest.mark.parametrize('valid', [True, False])
def test_backup_configuration_and_body_axes_are_verified(monkeypatch, valid):
    h = owner(monkeypatch)
    h.motion_base_frame = 'body'; h.exiting_behavior_frame = None
    f = Future(); h.exiting_behavior_future = f
    f.set_result(NS(values=[NS(type=4, string_value='body'),
                           NS(type=4, string_value='nav2_behaviors::BackUp' if valid else 'other')]))
    h.exiting_behavior_response(f)
    assert ExitingYieldLink.exiting_behavior_axes_match(h) is valid
    h.exiting_behavior_frame = 'other_body'
    h.exiting_yield_tf = NS(lookup_transform=lambda *a: NS(header=NS(stamp=Time()),
        transform=NS(translation=NS(x=0., y=0.), rotation=NS(x=0., y=0., z=.7, w=.7))))
    assert not ExitingYieldLink.exiting_behavior_axes_match(h)


@pytest.mark.parametrize('status,error', [(6, 0), (4, 714)])
def test_backup_abort_or_collision_result_is_never_success(monkeypatch, status, error):
    h = owner(monkeypatch); approach(h)
    g = Goal(); h.exiting_backup_client.future.set_result(g)
    g.result.set_result(NS(status=status, result=NS(error_code=error)))
    assert h.stop_active and not h.navigation_unresolved()
    assert h.operation_phase != 'WAIT_INITIAL_OPEN'


def test_status_arriving_before_acceptance_is_resolved_as_our_own_backup(monkeypatch):
    from action_msgs.msg import GoalStatusArray, GoalStatus
    h = owner(monkeypatch); approach(h)
    goal = Goal()
    s = GoalStatus(); s.status = 2; s.goal_info.goal_id.uuid = list(goal.goal_id.uuid)
    msg = GoalStatusArray(); msg.status_list = [s]
    h.exiting_backup_status(msg)
    assert h.nav_goal_uuid is None
    tick(h, cloud(.5), door='BLOCKED')
    assert not h.stop_active
    h.exiting_backup_client.future.set_result(goal)
    tick(h, cloud(.5), door='BLOCKED')
    assert not h.stop_active and goal.cancel_calls == 0


def test_blocked_door_invalidates_pending_entry_plan_before_approach_hold(monkeypatch):
    h = owner(monkeypatch)
    tick(h, cloud(1.))  # Open-door baseline.
    h.path_checking = True
    epoch = h.motion_epoch
    tick(h, cloud(.95), door='BLOCKED')
    assert not h.path_checking and h.motion_epoch == epoch+1 and not h.stop_active
    ElevatorEntryMapDiff.path_result_callback(h, None, 0., 0., epoch=epoch)
    for i in range(6): tick(h, cloud(.9-i*.05), door='BLOCKED')
    assert len(h.exiting_backup_client.sent) == 1 and not h.nav_client.sent


def test_preboard_data_stop_lock_cannot_start_a_backup(monkeypatch):
    h = owner(monkeypatch); h.preboard_data_waiting = True
    approach(h)
    assert not h.exiting_backup_client.sent and not h.exiting_yield_admission_ready()


def test_invalid_foot_sensor_cannot_be_hidden_by_good_upper_scan(monkeypatch):
    h = owner(monkeypatch)
    h.motion_base_frame = 'body'
    h.hokuyo_scan_topic = '/foot'
    h.latest_scan = evidence().scan
    h.latest_hokuyo_scan = evidence([float('nan')]*1441).scan
    h.latest_hokuyo_receipt = h.now
    with pytest.raises(ValueError, match='HOKUYO_SCAN_ALL_NAN'):
        ExitingYieldLink.exiting_yield_scene(h, h.now, h.now)


def return_owner(monkeypatch):
    h = owner(monkeypatch)
    h.exiting_yield_return_to_wait = True
    h.exiting_return_behavior_verified = True
    h.exiting_return_client = Nav()
    h.scene['front_free'] = True
    h.exiting_return_corridor = lambda *a: h.scene['front_free']
    return h


def complete_backup(h, distance=.32):
    original = (h.robot_x, h.robot_y, h.robot_yaw)
    approach(h)
    goal = Goal(); h.exiting_backup_client.future.set_result(goal)
    h.robot_x -= distance*math.cos(original[2])
    h.robot_y -= distance*math.sin(original[2])
    tick(h, np.empty((0, 2)))
    goal.result.set_result(NS(status=4, result=NS(error_code=0)))
    assert h.exiting_yield_stage == 'WAIT_CLEAR' and not h.quiet
    return original


def start_return(h):
    h.quiet = True
    for _ in range(24): tick(h, np.empty((0, 2)))
    assert h.exiting_yield_stage == 'RETURNING' and len(h.exiting_return_client.sent) == 1


def test_return_distance_and_arrival_use_aligned_pose_when_amcl_has_not_updated(monkeypatch):
    h = return_owner(monkeypatch)
    target = (h.robot_x, h.robot_y, h.robot_yaw)
    h.exiting_yield_wait_pose = target
    h.exiting_yield_body_pose = (target[0], target[1]-.32, target[2])
    assert not h.exiting_at_wait_pose()  # Old AMCL still reports the target.
    h.begin_exiting_return([], h.now)
    assert len(h.exiting_return_client.sent) == 1
    assert h.exiting_return_client.sent[0].target.x == pytest.approx(.32)
    assert h.exiting_yield_return_start == h.exiting_yield_body_pose
    h.exiting_yield_body_pose = target
    assert h.exiting_at_wait_pose()


def test_return_restores_saved_wait_pose_and_confirms_body_stop_before_entry(monkeypatch):
    h = return_owner(monkeypatch)
    original = complete_backup(h, .32)
    assert h.exiting_yield_wait_pose == original
    for _ in range(25): tick(h, np.empty((0, 2)))
    assert not h.exiting_return_client.sent  # Navigation result is not a body stop.
    start_return(h)
    forward = h.exiting_return_client.sent[0]
    assert forward.target.x == pytest.approx(.32)  # Measured displacement, not fixed .4 m.
    assert forward.speed == pytest.approx(.08)
    assert not h.nav_client.sent and not h.submit_navigation(0., 1., 'entry')
    g = Goal(); g.goal_id.uuid = bytes([9])*16
    h.exiting_return_client.future.set_result(g)
    h.robot_x, h.robot_y, h.robot_yaw = original
    tick(h, np.empty((0, 2)))
    g.result.set_result(NS(status=4, result=NS(error_code=0)))
    assert h.operation_phase == 'YIELD_WAIT_RETURN_STOP' and not h.quiet
    assert not h.submit_navigation(0., 1., 'entry')
    for _ in range(6): tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'YIELD_WAIT_RETURN_STOP'
    h.quiet = True; tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'WAIT_INITIAL_OPEN' and h.exiting_yield_admission_ready()
    assert h.exiting_yield_returned and h.exiting_yield_used and h.exiting_yield_wait_pose == original
    assert h.door_initial_open_confirmed_at is None and not h.nav_client.sent
    assert len(h.exiting_return_client.sent) == len(h.exiting_backup_client.sent) == 1


@pytest.mark.parametrize('blocker', ['person', 'door', 'front_unknown', 'server', 'behavior'])
def test_return_waits_for_clear_door_and_front_corridor(monkeypatch, blocker):
    h = return_owner(monkeypatch); complete_backup(h)
    h.quiet = True
    if blocker == 'front_unknown': h.scene['front_free'] = False
    if blocker == 'server': h.exiting_return_client.server_is_ready = lambda: False
    if blocker == 'behavior': h.exiting_return_behavior_verified = False
    for _ in range(26):
        tick(h, cloud(.5) if blocker == 'person' else np.empty((0, 2)),
             door='UNKNOWN' if blocker == 'door' else 'OPEN')
    assert not h.exiting_return_client.sent and not h.nav_client.sent
    assert h.exiting_yield_stage == 'WAIT_CLEAR' and not h.stop_active
    h.scene['front_free'] = True
    h.exiting_return_client.server_is_ready = lambda: True
    h.exiting_return_behavior_verified = True
    start_return(h)


@pytest.mark.parametrize('fault', ['person', 'blocked_door', 'unknown_door', 'front_obstacle', 'scan',
    'odom', 'imu', 'lateral', 'yaw', 'backwards', 'timeout', 'geometry', 'manual', 'foreign', 'stop_route'])
def test_return_faults_stop_and_cancel_without_reentering(monkeypatch, fault):
    h = return_owner(monkeypatch); complete_backup(h); start_return(h)
    g = Goal(); g.goal_id.uuid = bytes([9])*16
    h.exiting_return_client.future.set_result(g)
    if fault == 'front_obstacle': h.scene['front_free'] = False
    if fault == 'scan': h.exiting_yield_scene = lambda *a: (_ for _ in ()).throw(ValueError('YIELD_SCAN_STALE'))
    if fault == 'odom': h.lift_body_received = h.lift_body_stamp = None
    if fault == 'imu': h.lift_imu_readiness.ready = lambda *a: False
    if fault == 'lateral': h.robot_x += .15
    if fault == 'yaw': h.robot_yaw += .2
    if fault == 'backwards': h.robot_y -= .15
    if fault == 'timeout': h.now += 10.
    if fault == 'geometry': h.door_center_x += .1
    if fault == 'manual': h.request_motion_stop('MANUAL_STOP')
    if fault == 'foreign': h.lift_foreign_active_ids = {'other'}
    if fault == 'stop_route': h.stop_route.verified = False
    tick(h, cloud(.5) if fault == 'person' else np.empty((0, 2)),
         door={'blocked_door': 'BLOCKED', 'unknown_door': 'UNKNOWN'}.get(fault, 'OPEN'))
    assert h.stop_active and g.cancel_calls == 1
    assert h.safety_lock_pub.messages[-1].data and not h.nav_client.sent
    assert not h.exiting_yield_admission_ready()


@pytest.mark.parametrize('fault', ['lateral', 'yaw', 'distance', 'missing_target'])
def test_invalid_return_alignment_or_target_never_sends_forward(monkeypatch, fault):
    h = return_owner(monkeypatch); complete_backup(h)
    h.quiet = True
    if fault == 'lateral': h.robot_x += .12
    if fault == 'yaw': h.robot_yaw += .2
    if fault == 'distance': h.robot_y -= .4
    if fault == 'missing_target': h.exiting_yield_wait_pose = None
    for _ in range(24): tick(h, np.empty((0, 2)))
    assert h.stop_active and not h.exiting_return_client.sent


@pytest.mark.parametrize('position,yaw', [(.18, 0.), (0., .12)])
def test_action_success_with_wrong_wait_pose_never_allows_entry(monkeypatch, position, yaw):
    h = return_owner(monkeypatch); original = complete_backup(h); start_return(h)
    g = Goal(); h.exiting_return_client.future.set_result(g)
    h.robot_x, h.robot_y, h.robot_yaw = original
    h.robot_y -= position; h.robot_yaw += yaw
    g.result.set_result(NS(status=4, result=NS(error_code=0)))
    h.quiet = True; tick(h, np.empty((0, 2)))
    assert h.stop_active and h.stop_reason == 'YIELD_RETURN_POSE_MISMATCH'
    assert not h.nav_client.sent and not h.exiting_yield_returned


def test_denied_backup_does_not_request_a_return_from_the_same_wait_position(monkeypatch):
    h = return_owner(monkeypatch); h.scene['rear_free'] = False
    approach(h)
    for _ in range(24): tick(h, np.empty((0, 2)))
    assert h.operation_phase == 'WAIT_INITIAL_OPEN'
    assert not h.exiting_backup_client.sent and not h.exiting_return_client.sent


def test_return_status_before_acceptance_and_late_acceptance_after_manual_stop(monkeypatch):
    from action_msgs.msg import GoalStatusArray, GoalStatus
    h = return_owner(monkeypatch); complete_backup(h); start_return(h)
    g = Goal(); g.goal_id.uuid = bytes([9])*16
    s = GoalStatus(); s.status = 2; s.goal_info.goal_id.uuid = list(g.goal_id.uuid)
    msg = GoalStatusArray(); msg.status_list = [s]
    h.exiting_return_status(msg)
    tick(h, np.empty((0, 2)))
    assert not h.stop_active
    h.request_motion_stop('MANUAL_STOP')
    h.exiting_return_client.future.set_result(g)
    assert g.cancel_calls == 1
    g.result.set_result(NS(status=5, result=NS(error_code=0)))
    assert not h.navigation_unresolved() and h.stop_active
    for _ in range(24): tick(h, np.empty((0, 2)))
    assert not h.nav_client.sent and len(h.exiting_return_client.sent) == 1


@pytest.mark.parametrize('status,error', [(6, 0), (4, 723)])
def test_return_abort_or_collision_does_not_finish_yield(monkeypatch, status, error):
    h = return_owner(monkeypatch); complete_backup(h); start_return(h)
    g = Goal(); h.exiting_return_client.future.set_result(g)
    g.result.set_result(NS(status=status, result=NS(error_code=error)))
    assert h.stop_active and not h.exiting_yield_returned


@pytest.mark.parametrize('condition', ['free', 'nan', 'infinity', 'hit', 'foot_hit'])
def test_forward_return_requires_new_free_space_evidence(condition):
    dims = (.3, .3, .34, .34)
    samples = straight_samples(*dims, .4, .15)
    ranges = [3.]*1441
    if condition in ('nan', 'infinity', 'hit'):
        ranges[360:1081] = [{'nan': float('nan'), 'infinity': float('inf'), 'hit': .55}[condition]]*721
    sensors = [evidence(ranges)]
    if condition == 'foot_hit':
        foot = [3.]*1441; foot[720] = .55
        sensors.append(evidence(foot))
    assert straight_observed_free(sensors, samples, dims, .4, .15) is (condition == 'free')


def test_foreign_forward_behavior_prevents_new_entry_even_when_body_is_stopped(monkeypatch):
    h = return_owner(monkeypatch)
    tick(h, np.empty((0, 2)))
    assert h.exiting_yield_admission_ready()
    h.exiting_foreign_return_ids = {bytes([7])*16}
    assert not h.exiting_yield_admission_ready()
    assert not h.submit_navigation(0., 1., 'entry') and not h.nav_client.sent
