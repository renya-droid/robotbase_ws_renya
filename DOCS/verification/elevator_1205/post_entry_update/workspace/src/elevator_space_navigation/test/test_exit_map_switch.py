"""Exercise the actual handoff and Nav2 boundary without moving a robot."""

from concurrent.futures import Future
from types import SimpleNamespace
import threading
from pathlib import Path
import math

import pytest
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid

from elevator_space_navigation.exit_map_switch import ExitMapSwitch
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.arrival_geometry import DOOR_KEYS, frame, load_geometry, transfer_pose
from test_lift_cycle import Journey


class Client:
    def __init__(self):
        self.ready = True
        self.requests = []
        self.futures = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        future = Future()
        self.futures.append(future)
        return future


class Handoff(ExitMapSwitch):
    def __init__(self):
        self.params = {}
        self.messages = []
        self.statuses = []
        self.results = []
        self.clients = []
        self.stop_active = False
        self.operation_finished = False
        self.profile_ready = True
        self.costmap_profile_request = None
        self.motion_lock = threading.RLock()
        self.use_odom_pose = False
        self.pose_topic = '/amcl_pose'
        self.input_group = self.safety_group = None
        self.safety_event = lambda *a, **k: None
        self.clear_candidate_evaluation = lambda reason: None
        self.publish_geometry_markers = lambda: None
        self.exit_localization_ready = lambda: True
        self.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: None, nanoseconds=10**10))

    def declare_parameter(self, key, default):
        self.params.setdefault(key, default)

    def get_parameter(self, key):
        return SimpleNamespace(value=self.params[key])

    def create_client(self, *args):
        client = Client()
        self.clients.append(client)
        return client

    def create_publisher(self, *args):
        return SimpleNamespace(publish=self.messages.append)

    def create_subscription(self, *args, **kwargs):
        return SimpleNamespace()

    def create_timer(self, period, callback, **kwargs):
        return SimpleNamespace(period=period, callback=callback)

    def request_motion_stop(self, reason):
        self.stop_active = self.operation_finished = True
        self.stop_reason = reason

    def publish_status(self, text):
        self.statuses.append(text)

    def publish_experiment_result(self, text):
        self.results.append(text)

    def request_costmap_profile(self, profile):
        assert profile == 'normal'
        return self.profile_ready


def handoff(tmp_path, monkeypatch):
    obj = Handoff()
    target = tmp_path / 'destination.yaml'
    (tmp_path / 'destination.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    target.write_text('image: destination.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    obj.map_yaml_path = str(target)
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.Buffer', lambda: SimpleNamespace())
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.TransformListener', lambda *a, **kw: None)
    obj.params.update(switch_map_after_exit=True, exit_map_yaml_path=str(target),
                      exit_map_initial_pose=[12.0, 3.0, 1.57],
                      motion_base_frame='robot/base_footprint')
    obj.setup_exit_map_switch()
    obj.global_costmap_clear_client = Client()
    obj.local_costmap_clear_client = Client()
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.time.monotonic', lambda: 10.)
    return obj


def test_bank_geometry_is_deferred_until_a_verified_cabin_is_selected(tmp_path, monkeypatch):
    obj = Handoff()
    target = tmp_path / 'destination.yaml'
    (tmp_path / 'destination.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    target.write_text('image: destination.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    bank = tmp_path / 'bank.yaml'
    bank.write_text(yaml.safe_dump({'elevators': [{'id': 1, 'parameters': {}}]}))
    obj.map_yaml_path = str(target)
    obj.params.update(elevator_bank_config=str(bank), switch_map_after_exit=True,
                      exit_map_yaml_path=str(target), exit_map_initial_pose=[])
    original_get = obj.get_parameter
    def get_parameter(name):
        if name == 'exit_map_initial_pose':
            raise RuntimeError('ROS 2 leaves an empty array parameter uninitialized')
        return original_get(name)
    obj.get_parameter = get_parameter
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.Buffer', lambda: SimpleNamespace())
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.TransformListener', lambda *a, **kw: None)
    monkeypatch.setattr('elevator_space_navigation.elevator_bank.load_bank_arrivals',
                        lambda *args: {1: {'geometry_file': str(tmp_path/'arrival.yaml')}})
    obj.setup_exit_map_switch()
    assert obj.exit_map_geometry is None and obj.exit_bank_arrivals
    assert obj.exit_map_initial_pose == []
    obj.bank_enabled = True
    obj.bank_selected = None
    obj.begin_exit_map_switch()
    assert obj.stop_active and obj.stop_reason.startswith('EXIT_MAP_SWITCH_FAILED')


def finish_request(obj, client, response=None):
    obj.advance_exit_map_switch()
    if isinstance(response, LoadMap.Response) and response.result == 0:
        response.map = sample_map()
        obj.exit_map_callback(response.map)
    client.futures[-1].set_result(response)
    obj.advance_exit_map_switch()


def sample_map():
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.width = msg.info.height = 1
    msg.info.resolution = .05
    msg.info.origin.orientation.w = 1.
    msg.data = [0]
    return msg


def test_success_waits_for_all_responses_and_normal_profile(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch)
    # Use a real ROS stamp, without initializing a Node or ROS context.
    from builtin_interfaces.msg import Time
    obj.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time, nanoseconds=10**10))
    obj.begin_exit_map_switch()
    finish_request(obj, obj.exit_map_client, LoadMap.Response(result=0))
    assert obj.exit_map_requires_restart and obj.exit_map_switched
    assert not obj.messages[-1].data
    finish_request(obj, obj.exit_pose_client)
    pose = obj.exit_pose_client.requests[0].pose
    assert pose.pose.pose.position.x == 12.0
    assert pose.header.frame_id == 'map'
    obj.advance_exit_map_switch()
    assert obj.exit_map_stage == 'SETTLE'
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.time.monotonic', lambda: 13.)
    obj.advance_exit_map_switch()
    finish_request(obj, obj.global_costmap_clear_client)
    assert not obj.operation_finished
    finish_request(obj, obj.local_costmap_clear_client)
    obj.profile_ready = False
    obj.advance_exit_map_switch()
    assert not obj.messages[-1].data
    obj.profile_ready = True
    obj.advance_exit_map_switch()
    assert obj.operation_finished and obj.messages[-1].data
    assert not obj.stop_active
    assert obj.results[-1].startswith('MAP_SWITCH_DONE')


@pytest.mark.parametrize('result', [1, 2, 3, 255])
def test_load_failure_never_initializes_or_completes(tmp_path, monkeypatch, result):
    obj = handoff(tmp_path, monkeypatch)
    obj.begin_exit_map_switch()
    finish_request(obj, obj.exit_map_client, LoadMap.Response(result=result))
    assert obj.operation_phase == 'MAP_SWITCH_FAILED'
    assert obj.stop_active
    assert not obj.exit_pose_client.requests
    assert not any(msg.data for msg in obj.messages)


def test_unavailable_service_times_out(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch)
    obj.exit_map_client.ready = False
    obj.begin_exit_map_switch()
    obj.advance_exit_map_switch()
    assert not obj.exit_map_client.requests
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.time.monotonic', lambda: 41.)
    obj.advance_exit_map_switch()
    assert obj.operation_phase == 'MAP_SWITCH_FAILED'


def test_stop_while_loading_does_not_start_pose_request(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch)
    obj.begin_exit_map_switch()
    obj.advance_exit_map_switch()
    obj.stop_active = True
    obj.exit_map_client.futures[0].set_result(LoadMap.Response(result=0))
    obj.advance_exit_map_switch()
    assert not obj.exit_pose_client.requests
    assert not any(msg.data for msg in obj.messages)


def test_service_exception_is_reported(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch)
    obj.begin_exit_map_switch()
    obj.advance_exit_map_switch()
    obj.exit_map_client.futures[0].set_exception(RuntimeError('disconnected'))
    obj.advance_exit_map_switch()
    assert obj.operation_phase == 'MAP_SWITCH_FAILED'
    assert 'disconnected' in obj.statuses[-1]


def test_missing_destination_pose_is_rejected(tmp_path):
    obj = Handoff()
    target = tmp_path / 'destination.yaml'
    target.touch()
    obj.params.update(switch_map_after_exit=True, exit_map_yaml_path=str(target))
    with pytest.raises(ValueError, match='exit_map_initial_pose'):
        obj.setup_exit_map_switch()


@pytest.mark.parametrize('mode,enabled,stopped,status,expected', [
    ('force_exit', True, False, GoalStatus.STATUS_SUCCEEDED, 'SWITCHING_MAP'),
    ('force_exit', False, False, GoalStatus.STATUS_SUCCEEDED, 'FINISHED'),
    ('force_exit', True, True, GoalStatus.STATUS_SUCCEEDED, 'EXITING'),
    ('force_exit', True, False, GoalStatus.STATUS_ABORTED, 'STOP_LATCHED'),
    ('entry', True, False, GoalStatus.STATUS_SUCCEEDED, 'WAIT_CLOSE'),
])
def test_nav_result_only_successful_exit_starts_handoff(
        tmp_path, monkeypatch, mode, enabled, stopped, status, expected):
    obj = handoff(tmp_path, monkeypatch)
    obj.stop_active = stopped
    obj.motion_lock = threading.RLock()
    # Watchdog ownership/cancellation is exercised separately in test_motion_watchdog.
    def consume_result(future, token):
        if obj.stop_active:
            return None
        if future.result().status != GoalStatus.STATUS_SUCCEEDED:
            obj.operation_phase = 'STOP_LATCHED'
            return None
        return future.result()
    obj.consume_navigation_result = consume_result
    obj.switch_map_after_exit = enabled
    obj.operation_phase = 'EXITING'
    obj.latest_turn_angle_deg = 0.
    obj.use_full_door_cycle = obj.use_door_open_check = True
    obj.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9))
    obj.get_logger = lambda: SimpleNamespace(info=lambda _: None, warn=lambda _: None)
    future = Future()
    future.set_result(SimpleNamespace(status=status))
    ElevatorEntryMapDiff.nav_result_callback(obj, future, 1., 2., mode)
    assert obj.operation_phase == expected
    assert (obj.exit_map_stage == 'LOAD') == (expected == 'SWITCHING_MAP')


@pytest.mark.parametrize('exit_direction', ['forward', 'backward'])
@pytest.mark.parametrize('profile,cabin', [('current', None), ('nakanoshima', None),
                                        ('current_2cars', 2), ('current_2cars', 3)])
def test_selected_config_waits_for_whole_body_exit_and_stop_then_starts_immediately(
        tmp_path, monkeypatch, exit_direction, profile, cabin):
    obj = handoff(tmp_path, monkeypatch)
    events = []
    obj.safety_event = lambda name, **details: events.append((name, details))
    root = Path(__file__).resolve().parents[3]
    directory = root/'config' if profile=='current' else root/'config/profiles'/profile
    cfg = yaml.safe_load((directory/'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    if cabin is not None:
        from elevator_space_navigation.elevator_bank import load_bank_arrivals
        bank_path = directory/cfg['elevator_bank_config']
        elevators = yaml.safe_load(bank_path.read_text())['elevators']
        selected = next(e for e in elevators if e['id'] == cabin)
        obj.exit_bank_arrivals = load_bank_arrivals(elevators, bank_path, cfg['exit_map_yaml_path'])
        cfg.update(selected['parameters'])
        cfg['exit_map_geometry_file'] = obj.exit_bank_arrivals[cabin]['geometry_file']
        obj.exit_map_geometry_file = cfg['exit_map_geometry_file']
        obj.bank_enabled, obj.bank_selected = True, cabin
    assert cfg['switch_map_after_exit'] and not cfg['switch_map_before_exit']
    assert obj.motion_base_frame == cfg['motion_base_frame']
    geometry = Path(cfg['exit_map_geometry_file'])
    obj.exit_map_geometry = load_geometry(geometry if geometry.is_absolute() else directory/geometry)
    assert obj.exit_map_geometry['map_yaml_path'] == cfg['exit_map_yaml_path']
    obj.exit_map_yaml_path = cfg['exit_map_yaml_path']
    for key in DOOR_KEYS:
        setattr(obj, key, cfg[key])
    x, y, yaw = frame(cfg)
    # Use an actual stopped pose slightly offset from the commanded exit goal.
    obj.robot_x = x + math.cos(yaw)*.12 + math.sin(yaw)*1.1
    obj.robot_y = y + math.sin(yaw)*.12 - math.cos(yaw)*1.1
    obj.robot_yaw = yaw
    # The final measured yaw can differ from the commanded goal. Capture it
    # only after the whole footprint is outside and the robot has stopped.
    exit_yaw = yaw - math.pi/2 if exit_direction == 'forward' else yaw + math.pi/2
    obj.manual_goal_yaw = yaw + math.pi/2 if exit_direction == 'forward' else yaw - math.pi/2
    journey = Journey(exit_door_after_stop=cfg['lift_exit_door_after_imu_stop'],
                      auto_exit_after_stop_open=cfg['lift_auto_exit_after_stop_open'],
                      allow_closed_continuation=cfg.get('lift_allow_closed_continuation', False),
                      start_after_body_stop=cfg.get('lift_start_after_body_stop', False),
                      close_initial=False if cfg.get('lift_start_after_body_stop', False) else True)
    journey.arrival()
    assert not journey.gate.confirmed
    journey.now += .1
    journey.gate.receive(journey.packet('STOPPED_ESTIMATED'), journey.now, journey.now)
    journey.gate.tick(journey.now, journey.now, opened=True, door_observed_at=journey.now,
                      door_sample_stamp_ros=journey.now)
    assert journey.gate.can_exit(journey.now, journey.now)
    obj.lift_cycle = journey.gate; obj.lift_cycle_enabled = True
    obj.lift_times = lambda: (journey.now, journey.now)
    obj.lift_startup_snapshot = lambda: None
    obj.preboard_wait_tick = lambda: LiftCycleLink.preboard_wait_tick(obj)
    obj.lift_fault_stop = lambda: LiftCycleLink.lift_fault_stop(obj)
    obj.operation_phase = 'WAIT_EXIT_STOP'
    obj.exit_door_check_once = cfg['exit_door_check_once']
    obj.lift_exit_wait_at = journey.now; obj.lift_wait_timeout_sec = 120.
    obj.get_door_state = lambda: ('OPEN', True, False, {})
    obj.navigation_unresolved = lambda: False; obj.path_checking = False
    obj.lift_foreign_active_ids = set(); obj.inputs_valid = lambda: True
    state = dict(region='STRADDLING', quiet=True)
    obj.doorway_region = lambda: state['region']
    obj.lift_body_stopped = lambda *a: state['quiet']
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.time.monotonic', lambda: journey.now)
    LiftCycleLink.lift_tick(obj)
    assert obj.exit_map_stage is None and not obj.exit_map_client.requests
    state.update(region='OUTSIDE', quiet=False)
    LiftCycleLink.lift_tick(obj)
    assert not obj.exit_map_client.requests
    obj.robot_yaw = exit_yaw
    source_pose = (obj.robot_x, obj.robot_y, obj.robot_yaw)
    expected = transfer_pose(cfg, obj.exit_map_geometry, source_pose)
    state['quiet'] = True
    LiftCycleLink.lift_tick(obj)
    assert obj.operation_phase == 'SWITCHING_MAP' and len(obj.exit_map_client.requests) == 1
    assert obj.exit_map_client.requests[0].map_url == cfg['exit_map_yaml_path']
    assert obj.exit_map_expected_pose == pytest.approx(expected)
    assert obj.exit_map_expected_pose[2] == pytest.approx(exit_yaw)
    assert next(details for name, details in events if name == 'whole_body_exit_stopped')['source_pose'] == source_pose
    begin = next(details for name, details in events if name == 'exit_map_begin')
    assert begin['source_pose'] == source_pose
    assert begin['initial_pose'] == pytest.approx(expected)
    assert obj.exit_map_timer.period == .1
    assert not obj.messages[-1].data and not obj.operation_finished

    from builtin_interfaces.msg import Time
    obj.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time, nanoseconds=10**10))
    obj.exit_map_stage = 'INITIAL_POSE'
    obj.exit_map_future = None
    obj.advance_exit_map_switch()
    requested = obj.exit_pose_client.requests[-1].pose.pose.pose
    assert (requested.position.x, requested.position.y) == pytest.approx(expected[:2])
    actual_yaw = 2 * math.atan2(requested.orientation.z, requested.orientation.w)
    assert math.atan2(math.sin(actual_yaw - exit_yaw), math.cos(actual_yaw - exit_yaw)) == pytest.approx(0)


def test_map_response_requires_new_matching_publication(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch); obj.begin_exit_map_switch()
    obj.exit_map_client.futures[-1].set_result(LoadMap.Response(result=0, map=sample_map()))
    obj.advance_exit_map_switch()
    assert obj.exit_map_stage == 'LOAD' and not obj.exit_pose_client.requests
    obj.exit_map_observation = (9., obj.exit_expected_map_identity)
    obj.advance_exit_map_switch()
    assert obj.exit_map_stage == 'LOAD'
    obj.exit_map_callback(sample_map()); obj.advance_exit_map_switch()
    assert obj.exit_map_stage == 'INITIAL_POSE'


def test_wrong_map_response_stops_without_initial_pose(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch); obj.begin_exit_map_switch()
    wrong = sample_map(); wrong.data = [100]
    obj.exit_map_callback(wrong)
    obj.exit_map_client.futures[-1].set_result(LoadMap.Response(result=0, map=wrong))
    obj.advance_exit_map_switch()
    assert obj.stop_active and not obj.exit_pose_client.requests
    assert not any(m.data for m in obj.messages)


@pytest.mark.parametrize('failure', [None, 'pose_stamp', 'scan_stamp', 'tf_stamp', 'tf_unavailable', 'covariance',
                                     'position', 'yaw', 'tf_disagree', 'target_map', 'frame'])
def test_localization_gate_checks_new_target_pose_and_tf(tmp_path, monkeypatch, failure):
    from builtin_interfaces.msg import Time
    obj = handoff(tmp_path, monkeypatch); del obj.exit_localization_ready
    obj.exit_map_pose_requested_ros = 9.
    obj.exit_map_expected_pose = (12., 3., 0.)
    obj.robot_x, obj.robot_y, obj.robot_yaw = obj.exit_map_expected_pose
    obj.last_pose_frame = 'map'; obj.last_pose_covariance = (.01, .01, .01)
    assert obj.motion_base_frame == 'robot/base_footprint'
    health = {key: dict(valid=True, stamp_sec=10.) for key in ('scan', 'pose')}
    obj.input_health = lambda: health
    tr = SimpleNamespace(header=SimpleNamespace(stamp=Time(sec=10)), transform=SimpleNamespace(
        translation=SimpleNamespace(x=12., y=3., z=0.), rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    lookup_calls = []
    def lookup_transform(*args):
        lookup_calls.append(args)
        return tr
    obj.exit_tf_buffer = SimpleNamespace(lookup_transform=lookup_transform)
    obj.exit_map_callback(sample_map())
    if failure == 'pose_stamp': health['pose']['stamp_sec'] = 9.
    elif failure == 'scan_stamp': health['scan']['stamp_sec'] = 9.
    elif failure == 'tf_stamp': tr.header.stamp.sec = 9
    elif failure == 'tf_unavailable':
        def unavailable(*_args):
            raise RuntimeError('test TF receiver has no map frame')
        obj.exit_tf_buffer.lookup_transform = unavailable
    elif failure == 'covariance': obj.last_pose_covariance = (1., 1., .01)
    elif failure == 'position': obj.robot_x += 1.
    elif failure == 'yaw': obj.robot_yaw += 1.
    elif failure == 'tf_disagree': tr.transform.translation.x += .2
    elif failure == 'target_map': obj.exit_map_observation = None
    elif failure == 'frame': obj.last_pose_frame = 'odom'
    assert obj.exit_localization_ready() is (failure is None)
    if failure != 'tf_unavailable':
        assert lookup_calls[-1][:2] == ('map', 'robot/base_footprint')
    assert bool(obj.exit_map_wait_reasons) is (failure is not None)
    if failure == 'tf_unavailable':
        assert obj.exit_map_wait_reasons == ['TF_UNAVAILABLE']
        assert obj.exit_map_tf_error == 'RuntimeError: test TF receiver has no map frame'


def test_localization_instability_restarts_settle_and_prevents_done(tmp_path, monkeypatch):
    obj = handoff(tmp_path, monkeypatch); obj.begin_exit_map_switch()
    finish_request(obj, obj.exit_map_client, LoadMap.Response(result=0))
    from builtin_interfaces.msg import Time
    obj.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time, nanoseconds=10**10))
    finish_request(obj, obj.exit_pose_client)
    obj.advance_exit_map_switch()
    assert obj.exit_map_pose_stable_since == 10.
    obj.exit_localization_ready = lambda: False
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.time.monotonic', lambda: 11.)
    obj.advance_exit_map_switch()
    assert obj.exit_map_pose_stable_since is None and obj.exit_map_stage == 'SETTLE'
    obj.exit_localization_ready = lambda: True
    monkeypatch.setattr('elevator_space_navigation.exit_map_switch.time.monotonic', lambda: 13.)
    obj.advance_exit_map_switch()
    assert obj.exit_map_stage == 'SETTLE' and not obj.messages[-1].data


def test_main_loop_advances_stationary_handoff_even_while_amcl_is_pending():
    events = []
    obj = SimpleNamespace(bank_tick=lambda: None, maybe_start_on_closed_door=lambda: None,
        stop_active=False, navigation_unresolved=lambda: False, boarding_wait_tick=lambda: False,
        arrival_map_stage=None, entry_enabled=True, operation_finished=False, exit_map_stage='SETTLE',
        inputs_valid=lambda: False, advance_exit_map_switch=lambda: events.append('handoff'))
    ElevatorEntryMapDiff.main_loop(obj)
    assert events == ['handoff']


@pytest.mark.parametrize('failure', ['motion', 'navigation', 'foreign'])
def test_stationary_evidence_loss_aborts_handoff_before_more_services(tmp_path, monkeypatch, failure):
    obj = handoff(tmp_path, monkeypatch); obj.begin_exit_map_switch()
    obj.lift_cycle_enabled = True
    obj.lift_times = lambda: (10., 10.)
    obj.lift_body_stopped = lambda *a: failure != 'motion'
    obj.navigation_unresolved = lambda: failure == 'navigation'
    obj.lift_foreign_active_ids = {'external'} if failure == 'foreign' else set()
    obj.exit_map_client.futures[-1].set_result(LoadMap.Response(result=0, map=sample_map()))
    obj.exit_map_callback(sample_map())
    obj.advance_exit_map_switch()
    assert obj.stop_active and obj.exit_map_stage is None and not obj.exit_pose_client.requests
    assert not any(m.data for m in obj.messages)
