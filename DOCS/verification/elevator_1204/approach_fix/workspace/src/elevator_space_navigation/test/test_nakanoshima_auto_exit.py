"""Regression coverage for the optional before-exit handoff without ROS/motion.

Nakanoshima now selects the university's after-exit handoff. This fixture keeps
the former before-exit branch covered explicitly, rather than asserting that
the deployed site must continue to use it.
"""
import math
from pathlib import Path
from types import MethodType, SimpleNamespace as NS
from unittest.mock import patch

import pytest
import yaml
from builtin_interfaces.msg import Time as Stamp
from nav2_msgs.srv import LoadMap

from elevator_space_navigation.arrival_geometry import load_geometry
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.motion_watchdog import MotionWatchdog
from test_arrival_map import Handoff, sample_map
from test_lift_cycle import Journey


ROOT = Path(__file__).resolve().parents[3]
PROFILE = ROOT / 'config/profiles/nakanoshima'


def automatic_handoff():
    cfg = yaml.safe_load((PROFILE / 'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    cfg.update(switch_map_before_exit=True, switch_map_after_exit=False,
               arrival_exit_mode='auto', lift_allow_closed_continuation=False)
    site = yaml.safe_load((PROFILE / 'site.yaml').read_text())
    assert cfg['lift_auto_exit_after_stop_open'] and cfg['arrival_exit_mode'] == 'auto'
    assert not site['require_human_destination'] and not cfg.get('lift_require_human_destination', False)
    journey = Journey(exit_door_after_stop=cfg['lift_exit_door_after_imu_stop'],
                      auto_exit_after_stop_open=cfg['lift_auto_exit_after_stop_open'],
                      allow_closed_continuation=cfg['lift_allow_closed_continuation'],
                      start_after_body_stop=cfg['lift_start_after_body_stop'], close_initial=False,
                      wait_timeout=cfg['lift_wait_timeout_sec'])
    journey.arrival()
    h = Handoff()
    for key, value in cfg.items():
        setattr(h, key, value)
    h.now = journey.now + .1
    h.lift_cycle = journey.gate
    h.arrival_geometry = load_geometry(PROFILE / cfg['arrival_geometry_file'])
    h.arrival_map_stage = None
    h.operation_phase = 'WAIT_DESTINATION'
    h.operation_finished = h.path_checking = False
    h.navigation_unresolved = lambda: False
    h.lift_startup_snapshot = lambda: dict(ready=False)
    h.preboard_wait_tick = lambda: False
    h.lift_fault_stop = MethodType(LiftCycleLink.lift_fault_stop, h)
    h.lift_exit_allowed = MethodType(LiftCycleLink.lift_exit_allowed, h)
    h.robot_x, h.robot_y, h.robot_yaw = 228.801, 13.061, 0.
    h.get_logger = lambda: NS(info=lambda _: None, warn=lambda _: None, error=lambda _: None)
    h.elevator_polygon = list(zip(h.elevator_polygon_x, h.elevator_polygon_y))
    for name in ('configure_door_based_frame', 'world_to_elevator_local',
                 'robot_footprint_corners', 'elevator_local_to_world',
                 'wait_for_door_reopen_and_exit', 'prepare_navigation_after_elevator_move',
                 'force_exit_elevator'):
        setattr(h, name, MethodType(getattr(ElevatorEntryMapDiff, name), h))
    h.configure_door_based_frame()
    h.doorway_region = MethodType(MotionWatchdog.doorway_region, h)
    h.input_health = lambda: {'pose': dict(valid=True, stamp_sec=h.now),
                             'scan': dict(valid=True, stamp_sec=h.now)}
    h.inputs_valid = lambda: all(v['valid'] for v in h.input_health().values())
    h.body_quiet = True
    h.lift_body_stopped = lambda *args: h.body_quiet
    h.get_door_state = lambda: ('OPEN', True, False, {'open': 10})
    h.last_door_state_time = h.now
    h.last_door_scan_stamp = h.last_door_pose_stamp = h.now
    h.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(h.now*1e9), to_msg=lambda: Stamp(sec=int(h.now))))
    h.set_inflation_radius = lambda: None
    h.use_exit_path_precheck = False  # Nav2 submission is captured below; no action server.
    h.door_reopen_settle_sec = 3.
    h.sent, h.events, h.results = [], [], []
    h.send_nav_goal = lambda x, y, mode: h.sent.append((x, y, mode)) or True
    h.safety_event = lambda event, **kw: h.events.append(event)
    h.publish_experiment_result = h.results.append
    return h, journey


def keep_fresh(h, j, delta=.1):
    h.now += delta
    j.now = h.now
    assert h.lift_cycle.receive(j.packet('STOPPED_ESTIMATED'), h.now, h.now)
    h.last_door_state_time = h.last_door_scan_stamp = h.last_door_pose_stamp = h.now


@pytest.mark.parametrize('x,expected', [(3.3, 'INSIDE'), (.8, 'OUTSIDE'), (2.006, 'STRADDLING')])
def test_before_exit_doorway_uses_arrival_frame_and_its_pose_barrier(x, expected):
    h, j = automatic_handoff()
    h.exit_map_switched = True
    h.exit_map_geometry = {}  # The after-exit handoff's fields are unrelated.
    h.exit_map_pose_requested_ros = h.now + 100
    h.arrival_pose_request_ros = h.now - 1
    h.robot_x, h.robot_y, h.robot_yaw = x, -.026, 0.
    assert h.doorway_region() == expected
    h.arrival_pose_request_ros = h.now
    assert h.doorway_region() == 'UNKNOWN'
    h.arrival_pose_request_ros = None
    assert h.doorway_region() == 'UNKNOWN'


@pytest.mark.parametrize('blocker', [None, 'pose', 'tf', 'door', 'body'])
def test_before_exit_stop_open_map_localization_exit_and_whole_body_stop(blocker):
    h, j = automatic_handoff()
    assert not h.lift_cycle.confirmed and not h.sent
    LiftCycleLink.lift_tick(h)
    assert h.lift_cycle.confirmed and 'automatic_exit_authorized' in h.events
    assert h.arrival_map_stage == 'LOAD' and h.operation_phase == 'ARRIVAL_MAP_SWITCH'

    h.advance_arrival_map()
    reply = LoadMap.Response(result=0, map=sample_map())
    h.exit_map_client.futures[-1].set_result(reply)
    h.arrival_map_callback(reply.map)
    h.advance_arrival_map()
    assert h.arrival_map_stage == 'INITIAL_POSE'
    assert h.exit_map_client.requests[0].map_url.endswith('/atc6.yaml')
    h.advance_arrival_map()
    h.exit_pose_client.futures[-1].set_result(None)
    h.advance_arrival_map()
    assert h.arrival_map_stage == 'WAIT_LOCALIZATION'
    h.robot_x, h.robot_y, h.robot_yaw = h.arrival_expected_pose
    del h.arrival_pose_ready  # Use the production AMCL/TF/door/map/footprint checks.
    h.motion_base_frame = 'robot/base_footprint'
    transform = NS(header=NS(stamp=Stamp()), transform=NS(
        translation=NS(x=h.robot_x, y=h.robot_y), rotation=NS(
            x=0., y=0., z=math.sin(h.robot_yaw/2), w=math.cos(h.robot_yaw/2))))
    h.arrival_tf_buffer = NS(lookup_transform=lambda *args: transform)

    def fresh():
        keep_fresh(h, j)
        transform.header.stamp.sec = int(h.now)
        transform.header.stamp.nanosec = round((h.now-int(h.now))*1e9)
    fresh()
    if blocker == 'pose':
        h.input_health = lambda: {'pose': dict(valid=True, stamp_sec=h.arrival_pose_request_ros),
                                 'scan': dict(valid=True, stamp_sec=h.now)}
    elif blocker == 'tf':
        transform.header.stamp.sec = int(h.arrival_pose_request_ros)-1
    elif blocker == 'door':
        h.get_door_state = lambda: ('UNKNOWN', False, False, {})
    elif blocker == 'body':
        h.body_quiet = False
    h.advance_arrival_map()
    assert not h.sent and not h.arrival_map_ready
    if blocker:
        assert not h.lift_exit_allowed()
        assert h.arrival_map_stage == 'WAIT_LOCALIZATION' or h.stop_active
        return
    for _ in range(25):
        fresh()
        h.advance_arrival_map()
        if h.arrival_map_stage == 'CLEAR_GLOBAL':
            break
    assert h.arrival_map_stage == 'CLEAR_GLOBAL'
    for client, stage in ((h.global_costmap_clear_client, 'CLEAR_LOCAL'),
                          (h.local_costmap_clear_client, 'READY')):
        fresh()
        h.advance_arrival_map()
        client.futures[-1].set_result(None)
        h.advance_arrival_map()
        assert h.arrival_map_stage == stage and not h.sent
    fresh()
    h.advance_arrival_map()
    assert h.arrival_map_ready and h.operation_phase == 'WAIT_REOPEN'
    h.wait_for_door_reopen_and_exit()
    assert not h.sent
    for _ in range(31):
        fresh()
    h.wait_for_door_reopen_and_exit()
    assert len(h.sent) == 1 and h.sent[0][2] == 'force_exit'
    assert h.operation_phase == 'EXITING'
    h.force_exit_elevator()
    assert len(h.sent) == 1

    # Nav2 success alone is not completion: confirm whole-body exit and stop.
    h.consume_navigation_result = lambda *args: NS(status=4)
    h.reset_lift_body_quiet = lambda: setattr(h, 'body_quiet', False)
    with patch('time.monotonic', return_value=h.now):
        ElevatorEntryMapDiff.nav_result_callback(h, None, *h.sent[0][:2], mode='force_exit')
    assert h.operation_phase == 'WAIT_EXIT_STOP' and not h.operation_finished
    h.robot_x, h.robot_y = h.sent[0][:2]
    h.robot_yaw = h.arrival_preview['yaw']
    fresh()
    LiftCycleLink.lift_tick(h)
    assert not h.operation_finished
    h.body_quiet = True
    fresh()
    LiftCycleLink.lift_tick(h)
    assert h.operation_phase == 'FINISHED' and h.lift_cycle.phase == 'COMPLETE'
    assert 'whole_body_exit_stopped' in h.events and any(r.startswith('GOAL_REACHED') for r in h.results)
    assert not h.stops
