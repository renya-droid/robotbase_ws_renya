"""Map boundaries stop navigation until both map loading and localization succeed."""

from concurrent.futures import Future
import json
from types import SimpleNamespace

from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State, TransitionEvent
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid
from PIL import Image
import pytest
from rclpy.time import Time
from robotbase_waypoint import navigation_guard as guard
from robotbase_waypoint import waypoint_follow as module
from robotbase_waypoint.waypoint_follow import (
    navigation_segment_end, waypoint_arrival_threshold, WaypointFollower,
)
from robotbase_waypoint.waypoint_io import Waypoint, write_waypoints
import yaml


def wp(number=1, **kwargs):
    """Return a compact route point."""
    return Waypoint(number, 2.0 * number, 0.0, 0.0, **kwargs)


@pytest.fixture
def follower(tmp_path, monkeypatch):
    """Exercise the state machine without ROS nodes or robot commands."""
    monkeypatch.setattr(module, 'monotonic', lambda: 100.0)
    monkeypatch.setattr(guard, 'monotonic', lambda: module.monotonic())
    node = WaypointFollower.__new__(WaypointFollower)
    node._init_shutdown_state()
    node.waypoints = [wp(change_map='next')]
    node.index = 0
    node.maps_dir = tmp_path / 'maps'
    node.waypoints_dir = tmp_path / 'waypoints'
    node.maps_dir.mkdir()
    node.waypoints_dir.mkdir()
    (node.maps_dir / 'next.yaml').write_text('image: next.pgm\n')
    write_waypoints(str(node.waypoints_dir / 'next.yaml'), [wp(3), wp(4)])
    node.loop = False
    node.navigation_only = False
    node.map_switch = None
    node.map_switch_timeout_sec = 60.0
    node.map_switch_settle_sec = 2.0
    node.map_frame = 'map'
    node.precise_threshold = 0.35
    node.goal_serial = 0
    node.goal_records = {}
    node.goal_handle = None
    node.goal_result_future = None
    node.finished = False
    node.holding_stop = False
    node.events = []
    node.get_node_names = lambda: ['amcl', 'map_server']
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=10))
    node.get_logger = lambda: SimpleNamespace(
        info=lambda *args: None, error=lambda *args: None, warning=lambda *args: None)
    node.tf_retry_interval_sec = 2.0
    node.map_reload_limit = 3
    node.tf_edges = {}
    node.localization_states = {}
    node.lifecycle_pending = {}
    node.latest_map_identity = None
    node.latest_map_stamp = None
    node.static_map_ack = None
    node._poll_localization_active = lambda: True
    node._sample_tf_health = lambda: (False, 'test TF absent')
    node.parameters = []

    def set_parameters(values):
        node.parameters.extend(values)
        future = Future()
        future.set_result(SimpleNamespace(results=[SimpleNamespace(successful=True)]))
        return future

    node.map_parameters = node.mask_parameters = SimpleNamespace(
        services_are_ready=lambda: True, set_parameters=set_parameters)
    node._publish_stop = lambda value: node.events.append(('stop', value)) or True
    node._publish_safety_zero = lambda: node.events.append(('zero', None))
    node._configure_person_search = lambda: node.events.append(('camera', None))
    node._send_current_goal = lambda: node.events.append(('goal', node.index))
    node.initial_pose_publisher = SimpleNamespace(
        publish=lambda pose: node.events.append(('pose', pose)))
    node.route_markers = SimpleNamespace(
        message=None, publish=lambda: node.events.append(('markers', None)))
    node.load_future = Future()
    node.mask_future = Future()
    node.latest_mask_grid = None
    node.map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: (
            node.events.append(('load', request.map_url)) or node.load_future))
    node.mask_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: (
            node.events.append(('mask_load', request.map_url)) or node.mask_future))
    return node


def enable_destination_keepout(node):
    """Create a matching saved mask as the launch file would expect."""
    node.get_node_names = lambda: [
        'amcl', 'map_server', 'filter_mask_server', 'costmap_filter_info_server']
    map_path = node.maps_dir / 'next.yaml'
    Image.new('L', (2, 2), 255).save(node.maps_dir / 'next.pgm')
    meta = dict(image='next.pgm', mode='trinary', resolution=0.05,
                origin=[-1.0, -2.0, 0.0], negate=0,
                occupied_thresh=0.65, free_thresh=0.25)
    map_path.write_text(yaml.safe_dump(meta))
    out = node.maps_dir / '.keepout' / 'next'
    out.mkdir(parents=True)
    Image.new('L', (2, 2), 255).save(out / 'mask.png')
    (out / 'mask.yaml').write_text(yaml.safe_dump({**meta, 'image': 'mask.png'}))
    (out / 'settings.json').write_text(json.dumps(dict(
        source_map=str(map_path), enabled=True, shapes=[], operations=[],
        map_metadata=dict(resolution=0.05, origin=[-1.0, -2.0, 0.0],
                          size=[2, 2]))))


def destination_mask_message():
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.header.stamp = Time(seconds=11).to_msg()
    grid.info.width = grid.info.height = 2
    grid.info.resolution = 0.05
    grid.info.origin.position.x = -1.0
    grid.info.origin.position.y = -2.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * 4
    return grid


def start_loading(node, monkeypatch):
    """Finish zero settling and dispatch one map request."""
    node._start_map_switch()
    monkeypatch.setattr(module, 'monotonic', lambda: 101.0)
    node._continue_map_switch()
    node._continue_map_switch()


def finish_loading(node):
    grid = destination_mask_message()
    node.load_future.set_result(LoadMap.Response(result=0, map=grid))
    node._guard_map(grid)
    node._continue_map_switch()
    node._continue_map_switch()
    return grid


def test_boundary_splits_continuous_route_and_uses_precise_threshold():
    """Both navigation modes treat the map switch as a stopping task."""
    route = [wp(), wp(2, change_map='next'), wp(3)]
    assert navigation_segment_end(route, 0) == 1
    assert navigation_segment_end(route, 0, navigation_only=True) == 1
    assert waypoint_arrival_threshold(route[1], 1.0, 0.35) == 0.35


def test_success_waits_for_fresh_localization_before_restarting(follower, monkeypatch):
    """Never send the destination route before AMCL confirms the new pose."""
    start_loading(follower, monkeypatch)
    assert follower.map_switch['stage'] == 'loading'
    assert not any(event[0] == 'pose' for event in follower.events)
    finish_loading(follower)
    follower._map_barrier_ready = lambda state: state['pose_confirmed']
    initial = next(value for event, value in follower.events if event == 'pose')
    assert initial.pose.pose.position.x == 6.0
    monkeypatch.setattr(module, 'monotonic', lambda: 104.0)
    follower._continue_map_switch()
    assert not any(event[0] == 'goal' for event in follower.events)
    estimate = PoseWithCovarianceStamped()
    estimate.header.frame_id = 'map'
    estimate.pose = initial.pose
    estimate.header.stamp = Time(seconds=9).to_msg()
    follower._map_switch_amcl_pose(estimate)
    assert not follower.map_switch['pose_confirmed']
    estimate.header.stamp = Time(seconds=11).to_msg()
    follower._map_switch_amcl_pose(estimate)
    follower._continue_map_switch()
    assert follower.map_switch is None
    assert follower.index == 0
    assert follower.waypoints[0].number == 3
    assert follower.events[-1] == ('goal', 0)
    assert follower.holding_stop is False
    assert follower.route_markers.message is not None
    assert follower.parameters[-1].value == str(follower.maps_dir / 'next.yaml')


@pytest.mark.parametrize(
    'problem', ['keepout', 'slam', 'missing_map', 'missing_route', 'bad_route'])
def test_preflight_failure_never_calls_map_service(follower, problem):
    """Leave the current map untouched if destination validation fails."""
    if problem == 'keepout':
        follower.get_node_names = lambda: ['amcl', 'filter_mask_server']
    elif problem == 'slam':
        follower.get_node_names = lambda: ['slam_toolbox']
    elif problem == 'missing_map':
        (follower.maps_dir / 'next.yaml').unlink()
    elif problem == 'missing_route':
        (follower.waypoints_dir / 'next.yaml').unlink()
    else:
        (follower.waypoints_dir / 'next.yaml').write_text('waypoints: []\n')
    follower._start_map_switch()
    assert follower.finished and follower.holding_stop
    assert follower.map_switch['stage'] == 'fault'
    assert not any(event[0] == 'load' for event in follower.events)


def test_keepout_switch_loads_mask_before_map_and_waits_for_publication(
        follower, monkeypatch):
    enable_destination_keepout(follower)
    start_loading(follower, monkeypatch)
    assert follower.map_switch['stage'] == 'mask_loading'
    assert [event for event, _ in follower.events if event.endswith('load')] == ['mask_load']
    grid = destination_mask_message()
    follower.mask_future.set_result(LoadMap.Response(result=0, map=grid))
    follower._continue_map_switch()
    assert follower.map_switch['stage'] == 'mask_confirming'
    follower._continue_map_switch()
    assert not any(event == 'load' for event, _ in follower.events)
    follower._map_switch_mask(grid)
    follower._continue_map_switch()
    assert follower.map_switch['stage'] == 'ready'
    monkeypatch.setattr(module, 'monotonic', lambda: 104.0)
    follower._continue_map_switch()
    follower._continue_map_switch()
    assert follower.map_switch['stage'] == 'loading'
    assert [event for event, _ in follower.events if event.endswith('load')] == [
        'mask_load', 'load']
    assert not any(event == 'goal' for event, _ in follower.events)


def test_wrong_destination_mask_stops_before_changing_main_map(follower, monkeypatch):
    enable_destination_keepout(follower)
    start_loading(follower, monkeypatch)
    grid = destination_mask_message()
    grid.info.origin.position.x = 10.0
    follower.mask_future.set_result(LoadMap.Response(result=0, map=grid))
    follower._continue_map_switch()
    assert follower.map_switch['stage'] == 'fault'
    assert follower.holding_stop and follower.finished
    assert not any(event == 'load' for event, _ in follower.events)


def test_destination_keepout_cannot_be_enabled_without_filter_server(follower):
    enable_destination_keepout(follower)
    follower.get_node_names = lambda: ['amcl', 'map_server']
    follower._start_map_switch()
    assert follower.map_switch['stage'] == 'fault'
    assert not any(event == 'load' for event, _ in follower.events)


def test_missing_destination_mask_stops_before_any_load(follower):
    follower.get_node_names = lambda: [
        'amcl', 'map_server', 'filter_mask_server', 'costmap_filter_info_server']
    follower._start_map_switch()
    assert follower.map_switch['stage'] == 'fault'
    assert not any(event.endswith('load') for event, _ in follower.events)


def test_load_failure_keeps_original_route_and_holds_stop(follower, monkeypatch):
    """Inspect the LoadMap response code, even when the transport succeeded."""
    start_loading(follower, monkeypatch)
    follower.load_future.set_result(LoadMap.Response(result=3))
    follower._continue_map_switch()
    assert follower.map_switch['stage'] == 'ready'
    assert follower.waypoints[0].change_map == 'next'
    assert not any(event[0] in ('pose', 'goal') for event in follower.events)


@pytest.mark.parametrize('complete_load', [False, True])
def test_timeout_and_late_reply_cannot_resume(follower, monkeypatch, complete_load):
    """Service and AMCL timeouts latch a stop, including late service replies."""
    start_loading(follower, monkeypatch)
    if complete_load:
        finish_loading(follower)
    monkeypatch.setattr(module, 'monotonic', lambda: 161.0)
    follower._continue_map_switch()
    if not complete_load:
        follower.load_future.set_result(LoadMap.Response(result=0))
    follower._continue_map_switch()
    assert follower.finished and follower.holding_stop
    assert not any(event[0] == 'goal' for event in follower.events)


def test_shutdown_prevents_map_request(follower, monkeypatch):
    """An interrupted transition cannot mutate the map or start navigation."""
    follower._start_map_switch()
    follower.request_shutdown('test interrupt')
    monkeypatch.setattr(module, 'monotonic', lambda: 101.0)
    follower._continue_map_switch()
    assert not any(event[0] == 'load' for event in follower.events)


def test_wait_finishes_with_map_switch_instead_of_advancing(follower, monkeypatch):
    """A wait on a boundary runs before switching rather than skipping it."""
    follower.waypoints = [wp(wait_time=1.0, change_map='next')]
    follower.transition_in_progress = False
    follower.active_cancel_transition_generation = None
    follower.person_area_cancel_started_at = None
    follower._finish_arrival(1.0, True)
    assert follower.waiting_until is not None
    assert follower.map_switch is None
    follower.manual_paused = False
    follower.person_area_stop_pending = False
    follower.person_search_waiting = False
    follower.person_search_faulted = False
    follower.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=12))
    follower._timer_callback()
    assert follower.map_switch['stage'] == 'ready'
    assert not any(event[0] == 'goal' for event in follower.events)


def test_map_request_waits_for_confirmed_goal_cancellation(follower):
    """Entering the arrival radius alone cannot switch an active Nav2 map."""
    from action_msgs.msg import GoalInfo, GoalStatus

    follower.navigation_only = False
    follower.stop_duration = 5.0
    follower.cancel_transition_generation = 0
    follower.person_search_faulted = False
    follower.goal_handle = object()
    follower.goal_result_future = Future()
    cancel = Future()
    identity = GoalInfo()
    identity.goal_id.uuid = list(range(16))
    record = SimpleNamespace(goal_id=identity.goal_id)
    follower._record_for_handle = lambda handle: record
    follower._ensure_cancel_requested = lambda record: cancel
    follower._arrive_at_waypoint(exact_arrival=False)
    assert follower.transition_in_progress
    assert follower.map_switch is None
    cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[identity]))
    assert follower.map_switch is None
    follower.goal_result_future.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    assert follower.map_switch['stage'] == 'ready'
    assert not any(event[0] == 'load' for event in follower.events)


@pytest.mark.parametrize('stage', ['loading', 'localizing'])
def test_shutdown_blocks_late_map_or_localization_results(follower, monkeypatch, stage):
    """Late replies after Ctrl-C cannot publish poses or destination goals."""
    start_loading(follower, monkeypatch)
    if stage == 'localizing':
        finish_loading(follower)
        follower.map_switch['pose_confirmed'] = True
    follower.request_shutdown('test interrupt')
    before = len(follower.events)
    if stage == 'loading':
        follower.load_future.set_result(LoadMap.Response(result=0))
    monkeypatch.setattr(module, 'monotonic', lambda: 105.0)
    follower._continue_map_switch()
    assert follower.events[before:] == []


def prepare_barrier(node):
    """Supply independent evidence for this map/pose incarnation."""
    node.odom_frame, node.base_frame = 'robot/odom', 'robot/base_footprint'
    node._sample_tf_health = lambda: (True, '')
    node.tf_edges = {('map', 'robot/odom'): (12000000000, 104.),
                     ('robot/odom', 'robot/base_footprint'): (12000000000, 104.)}
    node.tf_buffer = SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
        transform=SimpleNamespace(translation=SimpleNamespace(x=6., y=0.),
                                  rotation=SimpleNamespace(z=0., w=1.))))
    node.map_switch['pose_confirmed'] = True
    node.static_map_ack = (node.map_switch['map_stamp'], 'map', module.monotonic())


@pytest.mark.parametrize('missing', ['map', 'amcl', 'tf', 'costmap', 'active', 'old_tf'])
def test_each_handoff_condition_is_required(follower, monkeypatch, missing):
    start_loading(follower, monkeypatch)
    finish_loading(follower)
    prepare_barrier(follower)
    state = follower.map_switch
    if missing == 'map':
        follower.latest_map_identity = 'old map'
    elif missing == 'amcl':
        state['pose_confirmed'] = False
    elif missing == 'tf':
        follower._sample_tf_health = lambda: (False, 'no transform')
    elif missing == 'costmap':
        follower.static_map_ack = (123, 'map', module.monotonic())
    elif missing == 'active':
        follower._poll_localization_active = lambda: False
    else:
        follower.tf_edges[('map', 'robot/odom')] = (9000000000, 101.)
    for t in [104., 105., 106.]:
        monkeypatch.setattr(module, 'monotonic', lambda t=t: t)
        follower._continue_map_switch()
    assert not any(event == 'goal' for event, _ in follower.events)
    assert follower.map_switch is state and follower.holding_stop


def test_amcl_restart_old_map_and_old_pose_cannot_resume(follower, monkeypatch):
    start_loading(follower, monkeypatch)
    grid = finish_loading(follower)
    prepare_barrier(follower)
    old_state = follower.map_switch
    event = TransitionEvent()
    event.goal_state.id = State.PRIMARY_STATE_INACTIVE
    follower._guard_lifecycle('amcl', event)
    assert old_state['stage'] == 'ready' and not old_state['pose_confirmed']
    assert not follower.tf_edges and follower.static_map_ack is None
    grid.data[0] = 100  # fallback to an old map, even with identical geometry
    follower._guard_map(grid)
    follower._continue_map_switch()
    assert not any(event == 'goal' for event, _ in follower.events)
    assert follower.waypoints[0].change_map == 'next'
    # A new LoadMap and initialpose are needed after reactivation.
    follower.load_future = Future()
    monkeypatch.setattr(module, 'monotonic', lambda: 104.)
    follower._continue_map_switch()
    follower._continue_map_switch()
    assert follower.map_switch['stage'] == 'loading'
    finish_loading(follower)
    prepare_barrier(follower)
    follower._continue_map_switch()  # starts stability interval
    monkeypatch.setattr(module, 'monotonic', lambda: 105.)
    follower._continue_map_switch()
    assert not any(event == 'goal' for event, _ in follower.events)
    monkeypatch.setattr(module, 'monotonic', lambda: 106.1)
    follower.static_map_ack = (follower.map_switch['map_stamp'], 'map', 106.)
    follower._continue_map_switch()
    assert follower.map_switch is None
    assert [value for event, value in follower.events if event == 'goal'] == [0]


def test_map_reload_exhaustion_holds_original_route(follower, monkeypatch):
    start_loading(follower, monkeypatch)
    state = follower.map_switch
    state.update(stage='ready', ready_at=100., reloads=3, reason='repeated lifecycle reset')
    follower._continue_map_switch()
    assert follower.finished and follower.holding_stop and state is not follower.map_switch
    assert follower.waypoints[0].change_map == 'next'
    assert not any(event == 'goal' for event, _ in follower.events)


def test_persist_parameter_failure_stops_before_loading(follower, monkeypatch):
    follower.map_parameters.set_parameters = lambda values: SimpleNamespace(
        done=lambda: True, result=lambda: SimpleNamespace(results=[
            SimpleNamespace(successful=False, reason='read only')]))
    start_loading(follower, monkeypatch)
    assert follower.finished and follower.map_switch['stage'] == 'fault'
    assert not any(event == 'load' for event, _ in follower.events)


@pytest.mark.parametrize('change', ['map', 'lifecycle'])
def test_map_or_localization_change_after_resume_stops_navigation(follower, monkeypatch, change):
    start_loading(follower, monkeypatch)
    grid = finish_loading(follower)
    prepare_barrier(follower)
    follower._continue_map_switch()
    monkeypatch.setattr(module, 'monotonic', lambda: 104.)
    follower.static_map_ack = (follower.map_switch['map_stamp'], 'map', 104.)
    follower._continue_map_switch()
    assert follower.map_switch is None
    faults = []
    follower._handle_failure = lambda reason, serial, **kwargs: faults.append((reason, kwargs))
    if change == 'map':
        grid.data[0] = 100
        follower._guard_map(grid)
    else:
        event = TransitionEvent()
        event.goal_state.id = State.PRIMARY_STATE_INACTIVE
        follower._guard_lifecycle('amcl', event)
    assert len(faults) == 1 and faults[0][1]['unconfirmed']
