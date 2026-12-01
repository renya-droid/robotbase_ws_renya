"""Offline callback comparison with recorded sensor data; no ROS context or I/O."""
import argparse
from datetime import datetime, timezone, timedelta
import importlib.util
import json
import math
from pathlib import Path
import threading
from types import MethodType, SimpleNamespace as NS
from unittest.mock import patch

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.input_health import InputHealth
from elevator_space_navigation.lift_cycle import LiftCycle
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.lift_readiness import ImuReadiness
from elevator_space_navigation.motion_watchdog import MotionWatchdog


HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('baseline_cycle', HERE/'before/src/elevator_space_navigation/elevator_space_navigation/lift_cycle.py')
baseline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(baseline)


class Owner(LiftCycleLink, MotionWatchdog):
    pass


class BaselineOwner(Owner):
    def lift_imu_callback(self, msg):
        packet = json.loads(msg.data)
        now, ros = self.lift_times()
        self.lift_imu_readiness.observe(packet, now, ros)
        if self.stop_active:
            return
        self.lift_cycle.receive(packet, now, ros)
        self.lift_fault_stop()


def run(bag, output, source):
    params = yaml.safe_load((source/'config/profiles/nakanoshima/entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    clock = [0., 0.]
    owners, histories, events = {}, {}, {}
    for name in ('before', 'after_with_recorded_stop', 'after_sensor_only'):
        n = BaselineOwner() if name == 'before' else Owner()
        for key, value in params.items():
            setattr(n, key, value)
        n.motion_lock = threading.RLock()
        n.lift_body_lock = threading.RLock()
        n.lift_times = lambda: tuple(clock)
        n.get_logger = lambda: NS(info=lambda _: None, warn=lambda _: None)
        n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(clock[1]*1e9)))
        n.input_trackers = {k: InputHealth(params[k+'_timeout_sec'], params[k+'_stamp_timeout_sec']) for k in ('scan', 'pose')}
        n.input_health = lambda n=n: {k: t.snapshot(*clock) for k, t in n.input_trackers.items()}
        n.inputs_valid = lambda n=n: all(v['valid'] for v in n.input_health().values())
        n.robot_x = n.robot_y = n.robot_yaw = None
        n.elevator_polygon = list(zip(n.elevator_polygon_x, n.elevator_polygon_y))
        n.door_source_valid = False
        n.door_state_stale_sec = 1.
        n.door_raw_state = 'UNKNOWN'
        n.door_confirmed_open = n.door_confirmed_closed = False
        n.door_state_summary = {}
        n.last_door_state_time = None
        n.observe_boarding_skip_door = lambda: None
        for method in ('configure_door_based_frame', 'world_to_elevator_local',
                       'robot_footprint_corners', 'door_state_callback', 'get_door_state'):
            setattr(n, method, MethodType(getattr(ElevatorEntryMapDiff, method), n))
        n.configure_door_based_frame()
        cls = baseline.LiftCycle if name == 'before' else LiftCycle
        kwargs = {} if name == 'before' else dict(allow_closed_continuation=True)
        n.lift_cycle = cls(wait_timeout=params['lift_wait_timeout_sec'], exit_door_after_stop=True, **kwargs)
        n.lift_imu_readiness = ImuReadiness(0., 1.5)
        n.stop_active = n.shutdown_requested = n.operation_finished = n.path_checking = False
        n.operation_phase = 'WAIT_START'
        n.nav_unresolved = False
        n.navigation_unresolved = lambda n=n: n.nav_unresolved
        n.lift_foreign_active_ids = set()
        n.lift_body_received = n.lift_body_stamp = n.lift_body_quiet_at = None
        n.lift_body_stop_hold_sec = .5
        n.arrival_map_stage = None
        n.arrival_map_ready = False
        n.lift_startup_snapshot = lambda: dict(ready=False)
        n.preboard_wait_tick = lambda: False
        n.publish_status = lambda _: None
        n.publish_experiment_result = lambda _: None
        n.safety_event = lambda event, name=name, **kw: events[name].append(dict(t=clock[0], event=event, **kw))
        def stop(reason, n=n):
            n.stop_active = True
            n.operation_phase = 'STOP_LATCHED'
            if n.lift_cycle.phase != 'FAULT':
                n.lift_cycle.fail(reason)
        n.request_motion_stop = stop
        owners[name], histories[name], events[name] = n, [], []
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    start = reader.get_metadata().starting_time.nanoseconds/1e9
    selected = ('/scan3', '/amcl_pose', '/odom', '/elevator_door_state', '/elevator_imu_monitor/state',
                '/elevator_safety_events', '/elevator_entry_state', '/elevator_manual_command')
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in selected}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    armed_at = None
    ignored_stop = []
    while reader.has_next():
        topic, raw, received = reader.read_next()
        clock[:] = [received/1e9-start, received/1e9]
        if clock[0] > 185.:
            break
        msg = deserialize_message(raw, types[topic])
        with patch('time.monotonic', return_value=clock[0]):
            if topic == '/elevator_safety_events':
                p = json.loads(msg.data)
                if p['event'] == 'phase_transition' and p['phase'] == 'WAIT_CLOSE' and armed_at is None:
                    armed_at = clock[0]
                    for n in owners.values():
                        n.lift_cycle.arm(*clock)
                        n.operation_phase = 'WAIT_CLOSE'
            elif topic == '/elevator_entry_state':
                p = json.loads(msg.data)
                for n in owners.values():
                    n.nav_unresolved = p['nav_unresolved']
                    n.path_checking = p['path_checking']
                    n.lift_foreign_active_ids = set(p['startup']['foreign_active_ids'])
            elif topic == '/elevator_manual_command' and msg.data == 'stop':
                for name, n in owners.items():
                    if name == 'after_sensor_only':
                        ignored_stop.append(dict(t=clock[0], command='stop'))
                    else:
                        n.request_motion_stop('OPERATOR_STOP')
            else:
                for n in owners.values():
                    if topic == '/scan3':
                        n.input_trackers['scan'].receive(msg, clock[0])
                    elif topic == '/amcl_pose':
                        n.input_trackers['pose'].receive(msg, clock[0])
                        p, q = msg.pose.pose.position, msg.pose.pose.orientation
                        n.robot_x, n.robot_y = p.x, p.y
                        n.robot_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    elif topic == '/odom':
                        n.lift_odom_callback(msg)
                    elif topic == '/elevator_door_state':
                        n.door_state_callback(msg)
                        if armed_at is not None:
                            n.lift_tick()
                    elif topic == '/elevator_imu_monitor/state':
                        n.lift_imu_callback(msg)
        if armed_at is not None:
            for name, n in owners.items():
                state = dict(phase=n.lift_cycle.phase, reason=n.lift_cycle.reason,
                             leg_id=n.lift_cycle.leg_id, opened=n.lift_cycle.exit_door_observed_after_stop)
                if not histories[name] or any(histories[name][-1][k] != v for k, v in state.items()):
                    histories[name].append(dict(t=clock[0], jst=datetime.fromtimestamp(clock[1], timezone(timedelta(hours=9))).isoformat(timespec='milliseconds'), **state))
    result = dict(bag=str(bag), armed_at=armed_at, history=histories, events=events,
                  ignored_stop_in_sensor_only=ignored_stop,
                  final={name: n.lift_cycle.snapshot() for name, n in owners.items()},
                  method='Production LiftCycleLink IMU and timer callbacks; recorded door callback; real input health, footprint doorway test and odometry body-stop checks. 0.1s door publications stand in for timer ticks. No ROS context or commands. Fixed sensor inputs do not reproduce Nav2/AMCL or physical response. after_with_recorded_stop honors the recorded operator stop. after_sensor_only explicitly omits that stop solely to inspect subsequent sensor-driven gate states; it is not a completed real run.')
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    assert result['final']['before']['reason'] == 'LIFT_MOVED_AFTER_STOP'
    assert result['final']['after_with_recorded_stop']['reason'] == 'OPERATOR_STOP'
    after = result['final']['after_sensor_only']
    assert after['phase'] == 'WAIT_DESTINATION' and after['leg_id'] == 2
    assert after['exit_door_observed_after_stop'] and not after['confirmed']
    assert len(events['after_sensor_only']) == 1
    for name, history in histories.items():
        print(name, json.dumps(history, ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(Path('/home/koko-chan-nuc/rosbag2_data/1129ele_2'), args.output, args.source)
