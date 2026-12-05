"""Inject TF outages into the production result/recovery callbacks."""

from concurrent.futures import Future
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import pytest
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from robotbase_waypoint import navigation_guard as guard
from robotbase_waypoint import waypoint_follow as follow
from robotbase_waypoint.waypoint_follow import GoalRecord, WaypointFollower
from robotbase_waypoint.waypoint_io import Waypoint
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


@pytest.fixture
def node(monkeypatch):
    node = WaypointFollower.__new__(WaypointFollower)
    node._init_shutdown_state()
    node.now = 100.0
    monkeypatch.setattr(guard, 'monotonic', lambda: node.now)
    node.index = 73
    node.waypoints = [Waypoint(i+1, float(i), 0., 0.) for i in range(253)]
    node.goal_serial = 7
    node.goal_records = {7: GoalRecord(accepted=True)}
    node.finished = node.manual_paused = False
    node.navigation_only = False
    node.stop_on_failure = True
    node.waiting_until = None
    node.tf_retry = node.tf_retry_index = node.tf_fault_at = None
    node.tf_retry_count = 0
    node.tf_fault_reason = ''
    node.tf_retry_limit = 3
    node.tf_retry_timeout_sec = 20.
    node.tf_retry_interval_sec = node.tf_recovery_stable_sec = 2.
    node.tf_freshness_sec = .5
    node.tf_good = False
    node._tf_health = lambda: (node.tf_good, '' if node.tf_good else 'map->odom missing')
    node.sent = []
    node.events = []
    node._send_current_goal = lambda: node.sent.append(node.index)
    node._publish_safety_zero = lambda: node.events.append('zero')
    node._publish_stop = lambda value: node.events.append(value) or True
    node.get_logger = lambda: SimpleNamespace(
        info=lambda text: node.events.append(text), warning=lambda text: node.events.append(text),
        error=lambda text: node.events.append(text))
    return node


def result(node, status=GoalStatus.STATUS_ABORTED, code=0):
    f = Future()
    f.set_result(SimpleNamespace(status=status, result=NavigateToPose.Result(error_code=code)))
    node._goal_result(f, node.goal_serial)


def test_wp74_is_held_and_same_point_resent_after_continuous_tf(node):
    result(node)
    assert node.index == 73 and node.tf_retry is not None and not node.sent
    for t in [101., 102., 103.18]:
        node.now = t
        node._continue_tf_retry()
        assert not node.sent
    node.tf_good = True
    node.now = 103.2
    node._continue_tf_retry()
    node.now = 104.
    node._continue_tf_retry()
    assert not node.sent
    node.tf_good = False  # A brief second loss must restart the stable window.
    node._continue_tf_retry()
    node.tf_good = True
    node.now = 105.
    node._continue_tf_retry()
    node.now = 107.1
    node._continue_tf_retry()
    assert node.sent == [73] and node.tf_retry is None and node.tf_retry_count == 1


def test_nonrecovering_tf_times_out_without_advancing(node):
    result(node)
    node.now = 120.1
    node._continue_tf_retry()
    assert node.finished and node.shutdown_request.requested
    assert node.index == 73 and not node.sent
    assert 'timed out' in node.shutdown_request.reason


def test_repeated_failures_reach_retry_limit(node):
    def send():
        node.sent.append(node.index)
        node.goal_serial += 1
        node.goal_records[node.goal_serial] = GoalRecord(accepted=True)

    node._send_current_goal = send
    for attempt in range(1, 4):
        node.tf_good = False
        result(node)
        assert node.tf_retry is not None and node.index == 73
        node.tf_good = True
        node.now += 1.
        node._continue_tf_retry()
        node.now += 2.1
        node._continue_tf_retry()
        assert node.tf_retry_count == attempt and len(node.sent) == attempt
    node.tf_good = False
    result(node)
    assert node.finished and 'limit' in node.shutdown_request.reason
    assert node.index == 73 and node.sent == [73, 73, 73]


@pytest.mark.parametrize('status,code,healthy', [
    (GoalStatus.STATUS_CANCELED, 0, False),
    (GoalStatus.STATUS_ABORTED, ComputePathToPose.Result.GOAL_OUTSIDE_MAP, False),
    (GoalStatus.STATUS_ABORTED, 9999, False),
    (GoalStatus.STATUS_ABORTED, 0, True),
])
def test_cancel_and_unidentified_failure_never_retry(node, status, code, healthy):
    node.tf_good = healthy
    result(node, status, code)
    assert node.finished and node.shutdown_request.requested
    assert node.tf_retry is None and not node.sent and node.index == 73


def test_supported_tf_error_waits_even_if_transform_already_recovered(node):
    node.tf_good = True
    result(node, code=ComputePathToPose.Result.TF_ERROR)
    assert node.tf_retry is not None and not node.sent


def test_success_without_fresh_tf_cannot_consume_waypoint(node):
    node.tf_edges = {}
    result(node, status=GoalStatus.STATUS_SUCCEEDED)
    assert node.finished and node.index == 73 and not node.sent


def test_static_localization_does_not_require_periodic_static_tf(node):
    node.map_frame, node.odom_frame, node.base_frame = 'map', 'robot/odom', 'robot/base_footprint'
    stamp = Time(seconds=100).to_msg()
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100))
    node.tf_edges = {('robot/odom', 'robot/base_footprint'): (100000000000, 100.)}
    node.static_tf_edges = {('map', 'robot/odom')}
    node.scans = {'robot/lidar_link': (stamp, 100.)}
    node.tf_buffer = SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
        header=SimpleNamespace(stamp=stamp)))
    assert WaypointFollower._tf_health(node) == (True, '')


def test_pause_invalidates_retry_and_old_success(node):
    result(node)
    node.map_switch = None
    node.manual_pause_started_at = None
    node.transition_in_progress = node.person_area_stop_pending = False
    node.person_search_waiting = node.person_search_faulted = False
    node._ensure_cancel_requested = lambda record: None
    response = node._set_paused(SimpleNamespace(data=True), SimpleNamespace())
    assert response.success and node.manual_paused and node.tf_retry is None
    f = Future()
    f.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
    node._goal_result(f, 7)
    assert node.index == 73 and not node.sent


def test_shutdown_during_retry_cannot_dispatch(node):
    result(node)
    node.request_shutdown('operator stopped')
    # The timer checks shutdown before entering the recovery state machine.
    node._publish_hokuyo_state = lambda: None
    node._timer_callback()
    assert not node.sent and node.index == 73


def test_duplicate_and_backwards_tf_do_not_count_as_new_updates(node):
    node.tf_edges = {}
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'robot/odom'
    tf.header.stamp = Time(seconds=10).to_msg()
    node._guard_tf(TFMessage(transforms=[tf]))
    node.now = 102.
    node._guard_tf(TFMessage(transforms=[tf]))
    tf.header.stamp = Time(seconds=9).to_msg()
    node._guard_tf(TFMessage(transforms=[tf]))
    assert node.tf_edges[('map', 'robot/odom')] == (10000000000, 100.)


def prepare_startup(node, monkeypatch, health):
    node.action_client = SimpleNamespace(wait_for_server=lambda **kwargs: True)
    node.action_name = 'navigate_to_pose'
    node._tf_health = health
    monkeypatch.setattr(follow, 'monotonic', lambda: node.now)
    monkeypatch.setattr(follow.rclpy, 'ok', lambda: True)

    def spin(_node, **kwargs):
        # Callback processing advances TF history, just as the real executor
        # fills a newly created listener's initially empty buffer.
        node.now += .1

    monkeypatch.setattr(follow.rclpy, 'spin_once', spin)


def test_start_waits_for_continuously_healthy_localization_before_first_goal(node, monkeypatch):
    def health():
        # Future-dated AMCL history initially cannot cover now. A later
        # brief outage must restart the continuous readiness window.
        good = node.now >= 101. and not 102. <= node.now < 102.5
        return good, '' if good else 'extrapolation into the past'

    prepare_startup(node, monkeypatch, health)
    node._send_current_goal = lambda: node.sent.append(node.now)
    node.start()
    assert len(node.sent) == 1 and node.sent[0] >= 104.5
    assert node.events.index('zero') < node.events.index(True)
    assert node.events.count(False) == 1  # Stop released only after readiness.
    assert not node.initial_localization_pending
    assert not node.shutdown_request.requested


def test_startup_without_localization_times_out_without_sending_goal(node, monkeypatch):
    prepare_startup(node, monkeypatch, lambda: (False, 'map->odom missing'))
    node.start()
    assert node.shutdown_request.requested and not node.sent
    assert 'Initial localization timed out: map->odom missing' == node.shutdown_request.reason
    assert False not in node.events


def test_shutdown_while_filling_initial_tf_history_never_sends_goal(node, monkeypatch):
    prepare_startup(node, monkeypatch, lambda: (True, ''))

    def stop_during_spin(_node, **kwargs):
        node.request_shutdown('operator stopped')

    monkeypatch.setattr(follow.rclpy, 'spin_once', stop_during_spin)
    node.start()
    assert not node.sent and False not in node.events


def test_startup_stop_release_failure_never_sends_goal(node, monkeypatch):
    prepare_startup(node, monkeypatch, lambda: (True, ''))
    node._publish_stop = lambda value: value
    node.start()
    assert not node.sent
    assert node.shutdown_request.reason == 'Initial localization stop release failed'


def test_resume_and_goal_dispatch_cannot_bypass_initial_localization(node):
    node.initial_localization_pending = True
    node._publish_hokuyo_state = lambda: None
    assert not WaypointFollower._send_current_goal(node)
    response = node._set_paused(SimpleNamespace(data=False), SimpleNamespace())
    assert not response.success and not node.sent
    assert 'Initial localization' in response.message


@pytest.fixture
def tf_probe(monkeypatch):
    """Use real tf2 interpolation with independently arriving TF and scans."""
    probe = guard.NavigationGuard()
    probe.now = 100.
    probe.map_frame, probe.odom_frame, probe.base_frame = (
        'map', 'robot/odom', 'robot/base_footprint')
    probe.tf_edges, probe.static_tf_edges, probe.scans = {}, set(), {}
    probe.tf_freshness_sec = .5
    probe.tf_buffer = Buffer()
    probe.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=probe.now))
    monkeypatch.setattr(guard, 'monotonic', lambda: probe.now)

    def add(parent, child, stamp, static=False):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.header.stamp = Time(seconds=stamp).to_msg()
        tf.transform.rotation.w = 1.
        if static:
            probe.tf_buffer.set_transform_static(tf, 'test')
            probe._guard_static_tf(TFMessage(transforms=[tf]))
        else:
            probe.tf_buffer.set_transform(tf, 'test')
            probe._guard_tf(TFMessage(transforms=[tf]))

    def scan(stamp):
        msg = LaserScan()
        msg.header.frame_id = 'robot/lidar_link'
        msg.header.stamp = Time(seconds=stamp).to_msg()
        probe._guard_scan(msg)

    probe.add_tf, probe.add_scan = add, scan
    add('map', 'robot/odom', 99.)
    add('map', 'robot/odom', 101.)
    add('robot/odom', 'robot/base_footprint', 99.6)
    add('robot/odom', 'robot/base_footprint', 99.98)
    add('robot/base_footprint', 'robot/lidar_link', 0., static=True)
    return probe


def test_scan_arriving_before_its_odom_tf_uses_fresh_preceding_scan(tf_probe):
    tf_probe.add_scan(99.9)
    tf_probe.add_scan(99.99)  # Newest scan is 10 ms ahead of the odom TF.
    with pytest.raises(TransformException):
        tf_probe.tf_buffer.lookup_transform('map', 'robot/lidar_link', Time(seconds=99.99))
    assert tf_probe._tf_health() == (True, '')


def test_pending_scan_without_transformable_predecessor_remains_unhealthy(tf_probe):
    tf_probe.add_scan(99.99)
    healthy, reason = tf_probe._tf_health()
    assert not healthy and 'no fresh transformable sample' in reason
    tf_probe.add_tf('robot/odom', 'robot/base_footprint', 100.)
    assert tf_probe._tf_health() == (True, '')


def test_old_transformable_scan_cannot_hide_pending_newest_scan(tf_probe):
    tf_probe.add_scan(99.4)  # Transformable, but outside the 0.5-second window.
    tf_probe.add_scan(99.99)
    assert not tf_probe._tf_health()[0]


def test_scan_history_cannot_hide_stale_tf_or_stale_scan_stream(tf_probe):
    tf_probe.add_scan(99.9)
    assert tf_probe._tf_health()[0]
    tf_probe.now = 100.6
    assert not tf_probe._tf_health()[0]
    tf_probe.add_tf('map', 'robot/odom', 101.6)
    tf_probe.add_tf('robot/odom', 'robot/base_footprint', 100.6)
    assert tf_probe._tf_health() == (False, 'scan robot/lidar_link is stale')


def test_one_scan_must_transform_to_both_map_and_odom(tf_probe):
    # The predecessor fits odom history but predates the map history; the
    # newest fits map history but is ahead of odom. Neither certifies health.
    tf_probe.tf_buffer.clear()
    tf_probe.add_tf('map', 'robot/odom', 99.95)
    tf_probe.add_tf('map', 'robot/odom', 101.)
    tf_probe.add_tf('robot/odom', 'robot/base_footprint', 99.6)
    tf_probe.add_tf('robot/odom', 'robot/base_footprint', 99.98)
    tf_probe.add_scan(99.9)
    tf_probe.add_scan(99.99)
    assert not tf_probe._tf_health()[0]


def test_timeout_records_last_failure_when_current_sample_is_healthy(node, monkeypatch):
    def health():
        # Repeated brief failures keep resetting readiness; make the sample
        # at the deadline healthy to reproduce the bag's empty timeout text.
        good = node.now >= 120. or int((node.now - 100.) * 10) % 3 != 0
        return good, '' if good else 'scan waiting for odom TF'

    prepare_startup(node, monkeypatch, health)
    node.start()
    assert not node.sent
    assert 'last failure: scan waiting for odom TF' in node.shutdown_request.reason


def test_elevator_route_can_start_without_controller_after_tf_is_ready(node, monkeypatch):
    node.waypoints[node.index] = Waypoint(74, 73., 0., 0., elevator=True)
    prepare_startup(node, monkeypatch, lambda: (True, ''))
    node.elevator_client = SimpleNamespace(service_is_ready=lambda: False)
    node.start()
    assert node.sent == [node.index] and not node.shutdown_request.requested
    assert not node.initial_localization_pending
