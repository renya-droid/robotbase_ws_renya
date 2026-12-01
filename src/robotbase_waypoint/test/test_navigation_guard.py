"""Inject TF outages into the production result/recovery callbacks."""

from concurrent.futures import Future
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import pytest
from rclpy.time import Time
from robotbase_waypoint import navigation_guard as guard
from robotbase_waypoint.waypoint_follow import GoalRecord, WaypointFollower
from robotbase_waypoint.waypoint_io import Waypoint
from tf2_msgs.msg import TFMessage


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
