"""No ROS node, publisher or action server: exercise the boarding/IMU barrier."""
import json
import threading
from types import SimpleNamespace as NS

import pytest
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from elevator_space_navigation.lift_cycle import LiftCycle
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_lift_cycle import Journey


def journey(**kwargs):
    return Journey(close_initial=False, start_after_body_stop=True,
                   exit_door_after_stop=True, **kwargs)


def door(j, opened=True, **changes):
    context = dict(opened=opened, door_observed_at=j.now, door_sample_stamp_ros=j.now)
    context.update(changes)
    j.gate.tick(j.now, j.now, **context)


@pytest.mark.parametrize('direction', ['UP', 'DOWN'])
def test_no_closure_or_open_edge_needed_for_stop_then_new_open(direction):
    j = journey(auto_exit_after_stop_open=True)
    assert j.gate.phase == 'WAIT_LIFT_START' and j.gate.leg_id == 1
    door(j)  # Still OPEN immediately after boarding; not an arrival.
    assert not j.gate.can_exit(j.now, j.now)
    j.arrival(direction)
    assert not j.gate.confirmed
    j.now += .1
    door(j)
    assert j.gate.can_exit(j.now, j.now) and j.gate.phase == 'READY_EXIT'


def test_entry_and_previous_trip_events_are_discarded_and_baseline_is_new():
    j = journey()
    j.arrival()
    old_id = j.gate.operation_id
    old = j.packet('UP_ACCELERATING_ESTIMATED')
    j.gate.arm(j.now, j.now)
    assert j.gate.operation_id != old_id and j.gate.packet_state is None
    assert not j.gate.receive(old, j.now+.1, j.now+.1)
    assert not j.gate.ready_baseline and j.gate.motion_at is None
    j.feed('STOPPED_ESTIMATED')
    assert j.gate.ready_baseline and j.gate.phase == 'WAIT_LIFT_START'
    j.feed('UP_ACCELERATING_ESTIMATED')
    assert j.gate.phase == 'WAIT_LIFT_STOP'
    j = journey()
    j.feed('UP_ACCELERATING_ESTIMATED')
    assert j.gate.reason == 'LIFT_MOTION_WITHOUT_NEW_BASELINE'


@pytest.mark.parametrize('state', ['UP_ACCELERATING_ESTIMATED', 'UP_CRUISING_ESTIMATED',
                                 'UP_BRAKING_ESTIMATED'])
def test_new_open_during_actual_imu_motion_faults(state):
    j = journey()
    j.feed('STOPPED_ESTIMATED'); j.feed('UP_ACCELERATING_ESTIMATED', 1.)
    j.feed(state)
    j.now += .01
    door(j)
    assert j.gate.phase == 'FAULT' and j.gate.reason == 'DOOR_OPEN_DURING_LIFT_MOTION'


def test_old_boarding_open_does_not_fault_motion_or_authorize_exit():
    j = journey(auto_exit_after_stop_open=True)
    old = j.now
    j.feed('STOPPED_ESTIMATED'); j.feed('UP_ACCELERATING_ESTIMATED')
    door(j, door_observed_at=old, door_sample_stamp_ros=old)
    assert j.gate.phase == 'WAIT_LIFT_STOP' and not j.gate.confirmed


def test_open_before_stop_hold_completes_is_ignored_then_new_open_works():
    j = journey(auto_exit_after_stop_open=True)
    j.feed('STOPPED_ESTIMATED'); j.feed('UP_ACCELERATING_ESTIMATED', 1.)
    j.feed('UP_CRUISING_ESTIMATED', 3.); j.feed('UP_BRAKING_ESTIMATED', 1.)
    j.feed('STOPPED_ESTIMATED', .5)
    early = j.now
    door(j)
    assert j.gate.phase == 'WAIT_LIFT_STOP' and not j.gate.confirmed
    j.feed('STOPPED_ESTIMATED', 1.)
    door(j, door_observed_at=early, door_sample_stamp_ros=early)
    assert j.gate.phase == 'WAIT_DESTINATION' and not j.gate.confirmed
    j.now += .1
    door(j)
    assert j.gate.can_exit(j.now, j.now)


@pytest.mark.parametrize('bad', ['receipt_before_stop', 'receipt_at_stop', 'scan_before_stop',
                               'missing_stamp', 'future_stamp', 'stale', 'blocked', 'unknown'])
def test_old_or_unusable_door_cannot_authorize_exit(bad):
    j = journey(auto_exit_after_stop_open=True); j.arrival(); j.now += .1
    context = {}
    if bad == 'receipt_before_stop': context['door_observed_at'] = j.gate.stop_confirmed_at-.01
    if bad == 'receipt_at_stop': context['door_observed_at'] = j.gate.stop_confirmed_at
    if bad == 'scan_before_stop': context['door_sample_stamp_ros'] = j.gate.stop_confirmed_ros-.01
    if bad == 'missing_stamp': context['door_sample_stamp_ros'] = None
    if bad == 'future_stamp': context['door_sample_stamp_ros'] = j.now+1.
    if bad == 'stale': context['door_observed_at'] = j.now-2.
    if bad in ('blocked', 'unknown'): context['opened'] = False
    door(j, **context)
    assert not j.gate.confirmed and not j.gate.can_exit(j.now, j.now)


@pytest.mark.parametrize('door_state', ['UNKNOWN', 'BLOCKED', 'CLOSED'])
def test_authorized_exit_still_needs_current_open_in_owner(door_state):
    j = journey(auto_exit_after_stop_open=True); j.arrival(); j.now += .1; door(j)
    assert j.gate.can_exit(j.now, j.now)
    n = boarding_owner(); n.now = j.now; n.lift_cycle = j.gate
    n.lift_cycle_enabled = True; n.operation_phase = 'WAIT_REOPEN'; n.path_checking = False
    n.navigation_unresolved = lambda: False
    n.get_door_state = lambda: (door_state, False, door_state == 'CLOSED', {})
    # Any attempt past the current door guard would need geometry/navigation
    # attributes that this passive owner deliberately does not have.
    ElevatorEntryMapDiff.force_exit_elevator(n)
    assert n.operation_phase == 'WAIT_REOPEN'


@pytest.mark.parametrize('kind', ['missing', 'gap', 'invalid'])
def test_new_mode_preserves_imu_faults(kind):
    j = journey(auto_exit_after_stop_open=True)
    if kind == 'missing':
        j.now += 2.; door(j)
    elif kind == 'gap':
        j.feed('STOPPED_ESTIMATED'); j.now += 2.
        j.gate.receive(j.packet('STOPPED_ESTIMATED'), j.now, j.now)
    else:
        j.feed('IMU_TIMEOUT')
    assert j.gate.phase == 'FAULT' and not j.gate.can_exit(j.now, j.now)


def test_floor_confirmation_remains_independent_of_body_stop_start_mode():
    j = journey(); j.arrival(); j.now += .1; door(j)
    assert not j.gate.can_exit(j.now, j.now)
    assert j.confirm() and j.gate.can_exit(j.now, j.now)


def boarding_owner(new_mode=True):
    n = LiftCycleLink()
    n.motion_lock = threading.RLock(); n.lift_body_lock = threading.RLock()
    n.now = 10.
    n.lift_times = lambda: (n.now, n.now)
    n.lift_startup_snapshot = lambda: None
    n.preboard_wait_tick = lambda: False
    n.stop_active = n.operation_finished = False
    n.operation_phase = 'WAIT_BOARD_STOP'
    n.lift_board_wait_at = n.now; n.lift_wait_timeout_sec = 120.
    n.lift_imu_readiness = NS(ready=lambda *a: True, observe=lambda *a: None)
    n.lift_body_received = n.lift_body_stamp = n.lift_body_quiet_at = None
    n.lift_body_stop_hold_sec = .5
    n.inputs_valid = lambda: True
    n.doorway_region = lambda: 'INSIDE'
    n.publish_status = lambda *a: None
    n.request_motion_stop = lambda reason: setattr(n, 'stop_active', True)
    n.lift_cycle = LiftCycle(start_after_body_stop=new_mode, exit_door_after_stop=True)
    return n


def odom(n, moving=False):
    msg = Odometry()
    msg.header.stamp.sec = int(n.now)
    msg.header.stamp.nanosec = round((n.now-int(n.now))*1e9)
    msg.twist.twist.angular.z = .1 if moving else 0.
    n.lift_odom_callback(msg)
    n.lift_tick()


@pytest.mark.parametrize('new_mode', [True, False])
def test_ros_boards_waits_for_new_body_stop_then_arms_correct_phase(new_mode):
    n = boarding_owner(new_mode)
    n.lift_cycle.receive({}, n.now, n.now)  # Inactive while entry motion is unfinished.
    odom(n, moving=True)
    assert n.operation_phase == 'WAIT_BOARD_STOP' and not n.lift_cycle.active
    for _ in range(7):
        n.now += .1; odom(n)
    assert n.operation_phase == ('WAIT_LIFT_START' if new_mode else 'WAIT_CLOSE')
    assert n.lift_cycle.armed_ros == n.now
    old = dict(schema=1, monitor_id='m', generation=1, frame_id='imu', sequence=1,
               sample_sequence=1, sample_stamp_ros=n.now-.1, sample_age_seconds=.1,
               calibrated=True, state='UP_ACCELERATING_ESTIMATED')
    n.lift_imu_callback(String(data=json.dumps(old)))
    assert n.lift_cycle.last_received is None and n.lift_cycle.motion_at is None


@pytest.mark.parametrize('failure', ['odom_missing', 'odom_stale', 'outside', 'inputs'])
def test_ros_does_not_arm_without_body_stop_inside_and_valid_inputs(failure):
    n = boarding_owner()
    if failure != 'odom_missing':
        n.lift_body_quiet_at = n.now-1.
        n.lift_body_received = n.lift_body_stamp = n.now-(1. if failure == 'odom_stale' else 0.)
    if failure == 'outside': n.doorway_region = lambda: 'OUTSIDE'
    if failure == 'inputs': n.inputs_valid = lambda: False
    n.lift_tick()
    assert n.operation_phase == 'WAIT_BOARD_STOP' and not n.lift_cycle.active


def test_ros_forwards_both_sensor_barriers_and_preserves_reset_setting():
    n = boarding_owner()
    j = journey(auto_exit_after_stop_open=True); j.arrival(); j.now += .1
    n.now = j.now; n.lift_cycle = j.gate; n.operation_phase = 'WAIT_DESTINATION'
    n.get_door_state = lambda: ('OPEN', True, False, {})
    n.last_door_state_time = n.last_door_scan_stamp = n.now
    n.last_door_pose_stamp = j.gate.stop_confirmed_ros
    n.lift_tick()
    assert not j.gate.confirmed
    n.last_door_pose_stamp = n.now
    n.safety_event = lambda *a, **kw: None
    n.lift_tick()
    assert n.operation_phase == 'WAIT_REOPEN' and j.gate.can_exit(n.now, n.now)
    n.lift_imu_freshness_sec = 1.5; n.lift_min_motion_sec = 2.; n.lift_stop_hold_sec = 1.
    n.lift_start_after_body_stop = n.lift_exit_door_after_imu_stop = True
    n.lift_auto_exit_after_stop_open = n.lift_allow_closed_continuation = False
    n.reset_lift_cycle()
    assert n.lift_cycle.start_after_body_stop and n.lift_cycle.phase == 'IDLE'


def test_new_mode_is_explicit_and_requires_after_stop_door_check():
    assert not LiftCycle().start_after_body_stop
    with pytest.raises(ValueError): LiftCycle(start_after_body_stop=True)
    with pytest.raises(ValueError): LiftCycle(start_after_body_stop=1, exit_door_after_stop=True)


@pytest.mark.parametrize('bad', ['receipt', 'scan', 'pose', 'stale', 'unknown'])
def test_async_exit_rechecks_current_door_even_after_previous_open_authorized(bad):
    class Parent:
        def submit_navigation(self, *args):
            pytest.fail('unauthorized asynchronous goal')
    class Owner(LiftCycleLink, Parent):
        pass
    n = Owner(); n.motion_lock = threading.RLock()
    j = journey(auto_exit_after_stop_open=True); j.arrival(); j.now += .1; door(j)
    n.lift_cycle_enabled = True; n.lift_cycle = j.gate; n.lift_times = lambda: (j.now, j.now)
    n.get_door_state = lambda: ('OPEN', True, False, {})
    n.last_door_state_time = n.last_door_scan_stamp = n.last_door_pose_stamp = j.now
    n.publish_status = lambda *a: None
    assert n.lift_exit_allowed()
    if bad == 'receipt': n.last_door_state_time = j.gate.stop_confirmed_at
    if bad == 'scan': n.last_door_scan_stamp = j.gate.stop_confirmed_ros
    if bad == 'pose': n.last_door_pose_stamp = j.gate.stop_confirmed_ros
    if bad == 'stale':
        j.feed('STOPPED_ESTIMATED', 2.)
        assert j.gate.can_exit(j.now, j.now)  # IMU permission alone is insufficient.
    if bad == 'unknown': n.get_door_state = lambda: ('UNKNOWN', False, False, {})
    assert not n.lift_exit_allowed() and not n.submit_navigation(0., 0., 'force_exit')


def test_legacy_without_any_closure_still_waits_even_with_imu_motion():
    j = Journey(close_initial=False, exit_door_after_stop=True)
    j.feed('STOPPED_ESTIMATED'); j.feed('UP_ACCELERATING_ESTIMATED', 1.)
    assert j.gate.phase == 'WAIT_CLOSE' and j.gate.motion_at is None


def test_ros_new_moving_open_latches_stop_and_stale_imu_cannot_exit():
    n = boarding_owner()
    j = journey(); j.feed('STOPPED_ESTIMATED'); j.feed('UP_ACCELERATING_ESTIMATED', 1.)
    n.now = j.now+.01; n.lift_cycle = j.gate; n.operation_phase = 'WAIT_LIFT_STOP'
    n.get_door_state = lambda: ('OPEN', True, False, {})
    n.last_door_state_time = n.last_door_scan_stamp = n.last_door_pose_stamp = n.now
    n.lift_tick()
    assert n.stop_active and j.gate.reason == 'DOOR_OPEN_DURING_LIFT_MOTION'
    j = journey(auto_exit_after_stop_open=True); j.arrival(); j.now += 2.; door(j)
    assert j.gate.reason == 'LIFT_IMU_STALE' and not j.gate.can_exit(j.now, j.now)
