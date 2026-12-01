"""ROS messages plus fake Nav2 futures/clocks: no ROS context or robot nodes."""

from concurrent.futures import Future
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS

import pytest
import yaml
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from builtin_interfaces.msg import Time as Stamp

from elevator_space_navigation.elevator_door_node import ElevatorDoorNode
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.elevator_entry_map_diff import restore_costmap_profile_on_shutdown
from elevator_space_navigation.input_health import InputHealth, InputHealthMixin
from elevator_space_navigation.motion_watchdog import MotionWatchdog
from elevator_space_navigation.boarding_admission import BoardingAdmission
from elevator_space_navigation.controller_weights import ControllerWeightProfile
from elevator_space_navigation.runtime_preflight import validate_mux


def message(stamp=100.):
    msg = LaserScan()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    return msg


@pytest.mark.parametrize('received,stamp,now,ros_now,expected', [
    (None, None, 100., 100., 'MISSING'),
    (100., 100., 100.2, 100.2, 'OK'),
    (100., 100., 102., 102., 'STALE_RECEIPT'),
    (100., 95., 100., 100., 'STALE_STAMP'),
    (100., 110., 100., 100., 'FUTURE_STAMP'),
    (100., 0., 100., 100., 'MISSING_STAMP'),
])
def test_input_health(received, stamp, now, ros_now, expected):
    tracker = InputHealth(1., 1.)
    if received is not None:
        tracker.receive(message(stamp), received)
    assert tracker.snapshot(now, ros_now)['state'] == expected


def test_duplicate_stamp_cannot_keep_paused_clock_fresh():
    tracker = InputHealth(1., 1.)
    tracker.receive(message(), 100.)
    tracker.receive(message(), 102.)
    assert tracker.snapshot(102., 100.)['state'] == 'STALE_STAMP'


def test_optional_header_reports_receipt_only():
    tracker = InputHealth(1., 1., require_stamp=False)
    tracker.receive(message(0), 100.)
    assert tracker.snapshot(100., 100.)['state'] == 'OK_RECEIPT_ONLY'


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class Goal:
    def __init__(self):
        self.accepted = True
        self.goal_id = NS(uuid=bytes(range(16)))
        self.result = Future()
        self.cancel = Future()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return self.cancel


class Nav:
    def __init__(self):
        self.future = Future()
        self.sent = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, msg):
        self.sent.append(msg)
        return self.future


class Harness(ControllerWeightProfile, BoardingAdmission, MotionWatchdog, InputHealthMixin):
    get_door_state = ElevatorEntryMapDiff.get_door_state
    door_state_callback = ElevatorEntryMapDiff.door_state_callback
    robot_footprint_corners = ElevatorEntryMapDiff.robot_footprint_corners
    world_to_elevator_local = ElevatorEntryMapDiff.world_to_elevator_local
    nav_result_callback = ElevatorEntryMapDiff.nav_result_callback
    manual_command_callback = ElevatorEntryMapDiff.manual_command_callback
    emergency_stop = ElevatorEntryMapDiff.emergency_stop
    reset_callback = ElevatorEntryMapDiff.reset_callback
    entry_start_callback = ElevatorEntryMapDiff.entry_start_callback
    publish_entry_state = ElevatorEntryMapDiff.publish_entry_state
    bank_snapshot = ElevatorEntryMapDiff.bank_snapshot
    clear_candidate_evaluation = ElevatorEntryMapDiff.clear_candidate_evaluation

    def __init__(self, monkeypatch):
        self.now = 100.
        monkeypatch.setattr('elevator_space_navigation.motion_watchdog.time.monotonic', lambda: self.now)
        monkeypatch.setattr('elevator_space_navigation.input_health.time.monotonic', lambda: self.now)
        self.params = {}
        self.setup_input_health()
        self.setup_motion_watchdog()
        self.stop_route = NS(verified=True, reason='MOCK_VERIFIED', poll=lambda: None,
                             snapshot=lambda: {'verified': True, 'reason': 'MOCK_VERIFIED'})
        self.input_trackers = {k: InputHealth(1., 1.) for k in ('scan', 'pose')}
        self.active_goal_handle = None
        self.stop_active = False
        self.stop_reason = None
        self.operation_phase = 'WAIT_INITIAL_OPEN'
        self.operation_finished = False
        self.entry_enabled = True
        self.goal_sent = self.path_checking = False
        self.use_door_open_check = True
        self.goal_timeout_sec = 60.
        self.robot_x, self.robot_y, self.robot_yaw = 0., -1., 0.
        self.latest_scan = message()
        self.robot_front_length = self.robot_rear_length = .3
        self.robot_left_width = self.robot_right_width = .29
        self.door_center_x = self.door_center_y = 0.
        self.door_axis_x, self.door_axis_y = 1., 0.
        self.inside_axis_x, self.inside_axis_y = 0., 1.
        self.door_raw_state = 'UNKNOWN'
        self.door_confirmed_open = self.door_confirmed_closed = False
        self.door_state_summary = dict(observed=0, open=0, closed=0, blocked=0)
        self.door_state_stale_sec = 1.
        self.last_door_state_time = None
        self.cmd_vel_pub, self.navigation_goal_pub = Publisher(), Publisher()
        self.state_pub = Publisher()
        self.marker_pub, self.candidate_diagnostics_pub = Publisher(), Publisher()
        self.nav_client = Nav()
        self.statuses, self.results = [], []
        self.current_goal_x = self.current_goal_y = None
        self.last_status_text = ''
        self.area_stats = None
        self.switch_map_after_exit = False
        self.exit_map_stage = None
        self.exit_map_switched = self.exit_map_requires_restart = False
        self.latest_turn_angle_deg = 0.
        self.use_full_door_cycle = True
        self.fresh()

    def declare_parameter(self, name, value):
        self.params[name] = value

    def get_parameter(self, name):
        return NS(value=self.params[name])

    def create_publisher(self, *args):
        return Publisher()

    def create_client(self, *args, **kwargs):
        return NS(service_is_ready=lambda: False)

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=int(self.now * 1e9),
                                 to_msg=lambda: Stamp(sec=int(self.now),
                                     nanosec=round((self.now-int(self.now))*1e9))))

    def get_logger(self):
        return NS(info=lambda _: None, warn=lambda _: None)

    def publish_status(self, text):
        self.statuses.append(text)
        self.last_status_text = text

    def publish_experiment_result(self, text):
        self.results.append(text)

    def create_goal_pose(self, x, y):
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = x, y
        return pose

    def fresh(self):
        for tracker in self.input_trackers.values():
            tracker.receive(message(self.now), self.now)
        self.door_state_callback(String(data='OPEN,confirmed_open=1,inputs_valid=1'))

    def accepted_goal(self):
        assert self.submit_navigation(0., 1., 'entry')
        goal = Goal()
        self.nav_client.future.set_result(goal)
        return goal

    def events(self):
        return [json.loads(msg.data) for msg in self.safety_event_pub.messages]


def test_normal_navigation_preserves_door_cycle(monkeypatch):
    h = Harness(monkeypatch)
    g = h.accepted_goal()
    h.watchdog_tick()
    assert not h.stop_active
    g.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert h.nav_terminal and h.operation_phase == 'WAIT_CLOSE'
    assert g.cancel_calls == 0


@pytest.mark.parametrize('state', ['UNKNOWN', 'CLOSED', 'BLOCKED', 'OPEN'])
def test_open_once_entry_continues_after_door_change(monkeypatch, state):
    h = Harness(monkeypatch)
    h.entry_door_check_once = True
    g = h.accepted_goal()
    h.door_state_callback(String(data=f'{state},confirmed_open=0,inputs_valid=1'))
    h.watchdog_tick()
    assert not h.stop_active and g.cancel_calls == 0
    assert h.entry_door_open_committed
    g.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert not h.entry_door_open_committed
    assert h.operation_phase == 'WAIT_CLOSE'


def test_open_once_door_outage_does_not_cancel_but_scan_loss_does(monkeypatch):
    h = Harness(monkeypatch)
    h.entry_door_check_once = True
    g = h.accepted_goal()
    h.last_door_state_time = None
    h.watchdog_tick()
    assert not h.stop_active and g.cancel_calls == 0
    h.input_trackers['scan'].receive(message(90.), h.now)
    h.watchdog_tick()
    assert h.stop_active and h.stop_reason.startswith('INPUT_INVALID')
    assert g.cancel_calls == 1 and not h.entry_door_open_committed


@pytest.mark.parametrize('mode', ['entry', 'force_exit'])
def test_open_once_never_bypasses_goal_admission(monkeypatch, mode):
    h = Harness(monkeypatch)
    h.entry_door_check_once = True
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    assert not h.submit_navigation(0., 1., mode)
    assert not h.nav_client.sent and not h.entry_door_open_committed


def test_open_once_does_not_skip_exit_door_monitor(monkeypatch):
    h = Harness(monkeypatch)
    h.entry_door_check_once = True
    assert h.submit_navigation(0., -1., 'force_exit')
    g = Goal()
    h.nav_client.future.set_result(g)
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    h.watchdog_tick()
    assert h.stop_reason == 'DOOR_NOT_CONFIRMED_OPEN' and g.cancel_calls == 1


@pytest.mark.parametrize('fault', ['outage', 'old_stamp', 'door_closed', 'door_blocked',
                                  'door_unknown', 'source_invalid', 'manual', 'watchdog_delay'])
def test_running_fault_latches_and_waits_for_terminal(monkeypatch, fault):
    h = Harness(monkeypatch)
    g = h.accepted_goal()
    h.watchdog_tick()
    if fault == 'outage':
        h.now += 2.
    elif fault == 'old_stamp':
        h.input_trackers['scan'].receive(message(90.), h.now)
    elif fault.startswith('door_'):
        h.door_state_callback(String(data=f'{fault[5:].upper()},confirmed_open=0,inputs_valid=1'))
    elif fault == 'source_invalid':
        h.door_state_callback(String(data='OPEN,confirmed_open=1,inputs_valid=0'))
    elif fault == 'manual':
        h.manual_command_callback(String(data='stop'))
    elif fault == 'watchdog_delay':
        h.now += .7
        h.fresh()
    h.watchdog_tick()
    assert h.stop_active and h.operation_phase == 'STOPPING'
    assert g.cancel_calls == 1 and h.active_goal_handle is g
    assert h.safety_lock_pub.messages[-1].data
    g.cancel.set_result(NS(return_code=0, goals_canceling=[NS(goal_id=g.goal_id)]))
    assert not h.nav_terminal  # ACK means canceling, not a terminal result.
    assert not h.reset_safety_stop()
    g.result.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    assert h.nav_terminal and h.operation_phase == 'STOP_LATCHED'
    assert any(e['event'] == 'cancel_response' for e in h.events())
    assert all(not e['physical_stop_verified'] for e in h.events())


def test_operator_takeover_waits_for_nav_terminal_and_disarms_elevator(monkeypatch):
    h = Harness(monkeypatch)
    goal = h.accepted_goal()
    h.request_motion_stop('TEST_FAULT')
    assert not h.handoff_to_operator()
    assert h.safety_lock_pub.messages[-1].data is True
    goal.result.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    assert h.handoff_to_operator()
    assert h.safety_lock_pub.messages[-1].data is False
    before = len(h.cmd_vel_pub.messages)
    h.watchdog_tick()
    assert len(h.cmd_vel_pub.messages) == before
    assert h.stop_active and h.operator_handoff
    assert not h.submit_navigation(0., 1., 'entry')
    h.entry_start_callback(NS(data=True))
    assert not h.entry_enabled
    h.manual_command_callback(String(data='stop'))
    assert h.stop_active and not h.operator_handoff
    assert h.safety_lock_pub.messages[-1].data is True


def test_operator_takeover_rejects_foreign_nav_goal(monkeypatch):
    h = Harness(monkeypatch)
    h.request_motion_stop('TEST_FAULT')
    h.lift_cycle_enabled = True
    h.lift_nav_status_seen = True
    h.lift_foreign_active_ids = {'foreign'}
    assert not h.handoff_to_operator()
    assert h.safety_lock_pub.messages[-1].data is True


def test_operator_takeover_disarms_preboard_wait(monkeypatch):
    h = Harness(monkeypatch)
    h.preboard_data_waiting = True
    assert h.safety_snapshot()['stop_latched']
    assert h.handoff_to_operator()
    assert not h.preboard_data_waiting
    assert h.stop_active and h.operator_handoff
    assert h.safety_lock_pub.messages[-1].data is False


def test_shutdown_after_operator_takeover_does_not_relock_keyop(monkeypatch):
    h = Harness(monkeypatch)
    h.request_motion_stop('TEST_FAULT')
    assert h.handoff_to_operator()
    h.timer = NS(cancel=lambda: None)
    h.dynamic_costmap_profile = False
    monkeypatch.setattr('elevator_space_navigation.elevator_entry_map_diff.rclpy.ok', lambda: True)
    restore_costmap_profile_on_shutdown(h, NS(spin_once=lambda **kw: None))
    assert h.safety_lock_pub.messages[-1].data is False
    assert h.operator_handoff
    assert h.events()[-2]['passive'] is True


@pytest.mark.parametrize('failure', ['reject', 'exception', 'timeout', 'wrong_goal', 'request_exception'])
def test_cancel_failure_keeps_lock_and_disallows_restart(monkeypatch, failure):
    h = Harness(monkeypatch)
    g = h.accepted_goal()
    if failure == 'request_exception':
        g.cancel_goal_async = lambda: (_ for _ in ()).throw(RuntimeError('cancel send failed'))
    h.request_motion_stop()
    if failure == 'reject':
        g.cancel.set_result(NS(return_code=1, goals_canceling=[]))
    elif failure == 'exception':
        g.cancel.set_exception(RuntimeError('transport lost'))
    elif failure == 'wrong_goal':
        g.cancel.set_result(NS(return_code=0, goals_canceling=[NS(goal_id=NS(uuid=bytes(16)))]))
    elif failure == 'timeout':
        h.now += 4.
        h.watchdog_tick()
    assert h.operation_phase in ('CANCEL_FAILED', 'CANCEL_TIMEOUT')
    assert h.active_goal_handle is g and not h.nav_terminal
    h.fresh()
    assert not h.reset_safety_stop()
    h.entry_start_callback(NS(data=True))
    assert h.stop_active and len(h.nav_client.sent) == 1


def test_stop_during_goal_acceptance_cancels_late_goal(monkeypatch):
    h = Harness(monkeypatch)
    h.submit_navigation(0., 1., 'entry')
    h.request_motion_stop()
    assert h.nav_pending
    g = Goal()
    h.nav_client.future.set_result(g)
    assert g.cancel_calls == 1 and h.stop_active
    # A late success cannot resume door-cycle handling.
    g.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert h.operation_phase == 'STOP_LATCHED'


def test_nav_acceptance_timeout_and_send_exception(monkeypatch):
    h = Harness(monkeypatch)
    h.submit_navigation(0., 1., 'entry')
    h.now += 4.
    h.fresh()
    h.watchdog_tick()
    assert h.stop_reason == 'NAV_ACCEPT_TIMEOUT'
    assert h.nav_pending and not h.reset_safety_stop()
    h = Harness(monkeypatch)
    h.nav_client.send_goal_async = lambda _: (_ for _ in ()).throw(RuntimeError('lost'))
    assert not h.submit_navigation(0., 1., 'entry')
    assert h.stop_active and h.navigation_unresolved()


def test_door_heartbeat_without_fresh_source_cannot_authorize(monkeypatch):
    h = Harness(monkeypatch)
    h.door_state_callback(String(data='OPEN,confirmed_open=1'))
    assert not h.get_door_state()[1]
    h.fresh()
    h.now += 2.
    h.door_state_callback(String(data='OPEN,confirmed_open=1,inputs_valid=1'))
    assert not h.get_door_state()[1]
    assert not h.submit_navigation(0., 1., 'entry')


def test_door_node_invalid_input_restarts_confirmation(monkeypatch):
    h = Harness(monkeypatch)
    published = Publisher()
    h.door_state_pub = published
    h.door_raw_state_since = None
    h.door_open_confirm_sec = h.door_close_confirm_sec = 1.
    h.last_logged_state = None
    h.last_status_log_time = 0.
    h.classify_door_state = lambda: ('OPEN', dict(observed=10, open=10, closed=0, blocked=0))
    ElevatorDoorNode.update_door_state(h)
    h.now += 1.1
    h.fresh()
    ElevatorDoorNode.update_door_state(h)
    assert 'confirmed_open=1' in published.messages[-1].data
    h.now += 2.
    ElevatorDoorNode.update_door_state(h)
    assert published.messages[-1].data.startswith('UNKNOWN,confirmed_open=0')
    assert 'inputs_valid=0' in published.messages[-1].data
    h.fresh()
    ElevatorDoorNode.update_door_state(h)
    assert 'confirmed_open=0' in published.messages[-1].data


def test_no_automatic_retreat_and_explicit_reset_requires_outside(monkeypatch):
    h = Harness(monkeypatch)
    h.request_motion_stop()
    h.robot_y = 0.
    assert h.doorway_region() == 'STRADDLING'
    assert not h.reset_safety_stop()
    h.robot_y = 1.
    assert not h.reset_safety_stop()
    h.robot_y = -1.
    assert h.reset_safety_stop()
    assert not h.safety_lock_pub.messages[-1].data
    assert not h.nav_client.sent


def test_destination_doorway_uses_rotated_map_frame_and_fresh_pose(monkeypatch):
    h = Harness(monkeypatch)
    h.exit_map_switched = True
    h.exit_map_pose_requested_ros = 99.
    h.exit_map_geometry = dict(door_left_x=10., door_left_y=10.,
        door_right_x=10., door_right_y=11., elevator_inside_sign=1.)
    h.robot_x, h.robot_y = 11., 10.5
    assert h.doorway_region() == 'OUTSIDE'
    h.robot_x = 9.
    assert h.doorway_region() == 'INSIDE'
    h.robot_x = 10.
    assert h.doorway_region() == 'STRADDLING'
    h.exit_map_pose_requested_ros = 100.
    assert h.doorway_region() == 'UNKNOWN'


def test_fixed_pose_handoff_never_compares_departure_door_on_target_map(monkeypatch):
    h = Harness(monkeypatch)
    h.exit_map_switched = True
    h.exit_map_pose_requested_ros = 99.
    h.exit_map_geometry = None
    h.exit_departure_outside_verified = True
    h.operation_finished = True
    assert h.doorway_region() == 'OUTSIDE'
    h.exit_departure_outside_verified = False
    assert h.doorway_region() == 'UNKNOWN'


def test_watchdog_can_run_while_planning_callback_waits(monkeypatch):
    h = Harness(monkeypatch)
    h.accepted_goal()
    started, release = threading.Event(), threading.Event()
    def planner():
        started.set()
        release.wait(2.)
    thread = threading.Thread(target=planner)
    thread.start()
    try:
        assert started.wait(1.)
        h.now += 2.
        h.watchdog_tick()
        assert h.stop_active
    finally:
        release.set()
        thread.join()


def test_actual_callback_groups_allow_monitor_during_default_group_callback(monkeypatch):
    h = Harness(monkeypatch)
    default_group = MutuallyExclusiveCallbackGroup()
    class Entity:
        pass
    groups = [default_group, h.safety_group, h.input_group]
    entities = [Entity() for _ in groups]
    for group, entity in zip(groups, entities):
        group.add_entity(entity)
        assert group.beginning_execution(entity)
    for group, entity in zip(groups, entities):
        group.ending_execution(entity)


def test_late_planner_response_cannot_restart_after_reset(monkeypatch):
    h = Harness(monkeypatch)
    old_epoch = h.motion_epoch
    h.request_motion_stop()
    assert h.reset_safety_stop()
    future = Future()
    future.set_result(Goal())
    ElevatorEntryMapDiff.path_goal_response_callback(h, future, 0., 1., 'entry', old_epoch)
    assert not h.nav_client.sent


@pytest.mark.parametrize('mode', ['reject', 'abort', 'result_exception'])
def test_navigation_failures_are_latched(monkeypatch, mode):
    h = Harness(monkeypatch)
    if mode == 'reject':
        h.submit_navigation(0., 1., 'entry')
        goal = Goal()
        goal.accepted = False
        h.nav_client.future.set_result(goal)
        assert h.nav_terminal
    else:
        goal = h.accepted_goal()
        if mode == 'abort':
            goal.result.set_result(NS(status=GoalStatus.STATUS_ABORTED))
            assert h.nav_terminal
        else:
            goal.result.set_exception(RuntimeError('lost result'))
            assert not h.nav_terminal
    assert h.stop_active


def test_startup_waits_for_explicit_start_without_stopping_robot(monkeypatch):
    h = Harness(monkeypatch)
    h.create_timer = lambda *args, **kwargs: NS(callback_group=kwargs['callback_group'])
    h.start_motion_watchdog()
    assert not h.stop_active and not h.entry_enabled
    assert h.operation_phase == 'WAIT_START'
    assert h.watchdog_timer.callback_group is h.safety_group
    assert not h.safety_lock_pub.messages and not h.cmd_vel_pub.messages
    h.watchdog_tick()
    assert not h.safety_lock_pub.messages and not h.cmd_vel_pub.messages
    h.entry_start_topic = '/elevator_entry_start'
    h.entry_start_callback(NS(data=True))
    assert h.entry_enabled and not h.stop_active
    assert h.safety_lock_pub.messages[-1].data is False
    assert not h.nav_client.sent


@pytest.mark.parametrize('fault', ['stale_pose', 'mux', 'inside'])
def test_invalid_start_reports_reason_without_latching_startup_stop(monkeypatch, fault):
    h = Harness(monkeypatch)
    h.entry_enabled = False
    if fault == 'stale_pose':
        h.now += 2.
        h.record_input('scan', message(h.now))
        expected = 'pose=STALE_RECEIPT'
    elif fault == 'mux':
        h.stop_route.verified = False
        h.stop_route.reason = 'MUX_CONFIG_MISMATCH'
        expected = 'MUX_CONFIG_MISMATCH'
    else:
        h.robot_y = 1.
        expected = 'INSIDE'
    h.entry_start_callback(NS(data=True))
    assert not h.entry_enabled and not h.stop_active
    assert not h.safety_lock_pub.messages and not h.nav_client.sent
    assert expected in h.statuses[-1]


def test_missing_loaded_stop_route_prevents_motion_and_stops_active_goal(monkeypatch):
    h = Harness(monkeypatch)
    h.stop_route.verified = False
    h.stop_route.reason = 'MUX_CONFIG_MISMATCH'
    assert not h.submit_navigation(0., 1., 'entry')
    assert not h.reset_safety_stop()
    h.stop_route.verified = True
    goal = h.accepted_goal()
    h.stop_route.verified = False
    h.watchdog_tick()
    assert h.stop_active and goal.cancel_calls == 1


def test_shutdown_does_not_restore_while_navigation_is_unresolved(monkeypatch):
    h = Harness(monkeypatch)
    h.accepted_goal()
    h.timer = NS(cancel=lambda: None)
    h.dynamic_costmap_profile = True
    restores = []
    h.request_costmap_profile = lambda *args, **kwargs: restores.append(args)
    monkeypatch.setattr('elevator_space_navigation.elevator_entry_map_diff.rclpy.ok', lambda: True)
    def spin_once(**kwargs):
        h.now += .1
        h.watchdog_tick()
    restore_costmap_profile_on_shutdown(h, NS(spin_once=spin_once), timeout_sec=.3)
    assert not restores and h.navigation_unresolved() and h.stop_active
    assert h.events()[-1]['event'] == 'shutdown_unconfirmed'


def test_existing_gui_fields_are_preserved(monkeypatch):
    h = Harness(monkeypatch)
    h.dynamic_costmap_profile = False
    h.publish_entry_state()
    state = json.loads(h.state_pub.messages[-1].data)
    assert {'enabled', 'phase', 'goal_sent', 'finished', 'area_stats', 'door',
            'goal_x', 'goal_y', 'status', 'safety'} <= state.keys()
    assert state['safety']['inputs']['scan']['state'] == 'OK'


def test_mux_config_uses_dedicated_persistent_lock():
    path = Path(__file__).parents[3] / 'reference/twist_mux.example.yaml'
    config = yaml.safe_load(path.read_text())
    assert validate_mux(config)['priority'] == 254
    del config['twist_mux']['ros__parameters']['locks']['elevator_stop']
    with pytest.raises(ValueError):
        validate_mux(config)


def test_stop_output_and_map_handoff_cannot_be_reset_into_motion(monkeypatch):
    h=Harness(monkeypatch)
    h.request_motion_stop('ARRIVAL_MAP_FAILED test')
    assert h.safety_lock_pub.messages[-1].data is True
    twist=h.cmd_vel_pub.messages[-1]
    assert all(getattr(v,k)==0. for v in (twist.linear,twist.angular) for k in ('x','y','z'))
    h.exit_map_requires_restart=True
    assert not h.reset_safety_stop() and h.stop_active and not h.nav_client.sent


def test_nav2_events_keep_request_accept_result_and_error_details(monkeypatch):
    h=Harness(monkeypatch);h.submit_navigation(.1,.2,'entry')
    goal=Goal();h.nav_client.future.set_result(goal)
    goal.result.set_result(NS(status=GoalStatus.STATUS_ABORTED,result=NS(error_code=42,error_msg='controller test failure')))
    events=h.events();names=[e['event'] for e in events]
    assert names.index('nav_requested')<names.index('nav_accepted')<names.index('nav_terminal_result')
    result=next(e for e in events if e['event']=='nav_terminal_result')
    assert result['error_code']==42 and result['error_msg']=='controller test failure'
    request=next(e for e in events if e['event']=='nav_requested')
    assert request['x']==.1 and request['y']==.2 and 'frame_id' in request and 'yaw' in request
    assert all('stamp_ros' in e and 'steady_time_sec' in e for e in events)


@pytest.mark.parametrize('profile,success,pending,expected', [
    ('normal', True, None, True), ('entry', True, None, False),
    ('normal', False, None, False), ('normal', True, 'normal', False)])
def test_waypoint_readonly_handoff_state(monkeypatch, profile, success, pending, expected):
    h = Harness(monkeypatch)
    h.dynamic_costmap_profile = True
    h.costmap_profile_state = profile
    h.costmap_profile_success = success
    h.costmap_profile_request = pending
    h.publish_entry_state()
    first = json.loads(h.state_pub.messages[-1].data)
    h.publish_entry_state()
    second = json.loads(h.state_pub.messages[-1].data)
    assert first['normal_profile_ready'] is expected
    assert first['nav_unresolved'] == h.navigation_unresolved()
    assert second['state_sequence'] == first['state_sequence'] + 1
    assert second['stamp_ros'] >= first['stamp_ros']


@pytest.mark.parametrize('region_y,phase,stops',[
    (-1.,'ENTERING',True),
    (0.,'ENTERING',True),
    (1.,'ENTERING',False),
    (1.,'EXITING',True),
])
def test_close_after_whole_body_boarding_is_distinct_from_crossing(monkeypatch,region_y,phase,stops):
    h=Harness(monkeypatch);h.entry_door_check_once=False
    h.robot_y=region_y;h.operation_phase=phase;h.goal_sent=True
    h.door_state_callback(String(data='CLOSED,confirmed_open=0,confirmed_closed=1,inputs_valid=1'))
    h.watchdog_tick()
    assert h.stop_active==stops


@pytest.mark.parametrize('state', ['UNKNOWN', 'CLOSED', 'BLOCKED', 'OPEN'])
def test_exit_open_once_continues_and_resets(monkeypatch, state):
    h = Harness(monkeypatch)
    h.exit_door_check_once = True
    assert h.submit_navigation(0., -1., 'force_exit')
    g = Goal()
    h.nav_client.future.set_result(g)
    h.door_state_callback(String(data=f'{state},confirmed_open=0,inputs_valid=1'))
    h.watchdog_tick()
    assert h.exit_door_open_committed
    assert not h.stop_active and g.cancel_calls == 0
    g.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert not h.exit_door_open_committed


def test_exit_open_once_keeps_initial_open_required(monkeypatch):
    h = Harness(monkeypatch)
    h.exit_door_check_once = True
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    assert not h.submit_navigation(0., -1., 'force_exit')
    assert not h.exit_door_open_committed and not h.nav_client.sent


def test_exit_open_once_keeps_scan_loss_stop(monkeypatch):
    h = Harness(monkeypatch)
    h.exit_door_check_once = True
    assert h.submit_navigation(0., -1., 'force_exit')
    g = Goal()
    h.nav_client.future.set_result(g)
    h.last_door_state_time = None
    h.watchdog_tick()
    assert not h.stop_active and g.cancel_calls == 0
    h.input_trackers['scan'].receive(message(90.), h.now)
    h.watchdog_tick()
    assert h.stop_reason.startswith('INPUT_INVALID') and g.cancel_calls == 1
    assert not h.exit_door_open_committed


def test_exit_open_once_keeps_manual_stop(monkeypatch):
    h = Harness(monkeypatch)
    h.exit_door_check_once = True
    assert h.submit_navigation(0., -1., 'force_exit')
    g = Goal()
    h.nav_client.future.set_result(g)
    h.request_motion_stop('MANUAL_STOP')
    assert h.stop_active and not h.exit_door_open_committed
    assert g.cancel_calls == 1
