#!/usr/bin/env python3
"""Exercise production door callbacks and lift gate offline; no ROS nodes."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from types import MethodType, SimpleNamespace as NS
from unittest.mock import patch

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from elevator_space_navigation.elevator_door_node import ElevatorDoorNode
from elevator_space_navigation.lift_cycle import LiftCycle


def harness(params, offset):
    h = NS(**params)
    h.door_inside_plane_offset_m = offset
    h.robot_x = h.robot_y = h.robot_yaw = h.latest_scan = None
    h.door_raw_state = 'UNKNOWN'
    h.door_raw_state_since = None
    h.door_confirmed_open = h.door_confirmed_closed = False
    h.last_logged_state = None
    h.last_status_log_time = 0.
    h.observation_guard_enabled = False
    h.get_logger = lambda: NS(info=lambda _: None, error=lambda _: None)
    h.door_state_pub = NS(publish=lambda _: None)
    for method in ['configure_door_based_frame', 'world_to_elevator_local',
                   'classify_door_state', 'update_door_state']:
        setattr(h, method, MethodType(getattr(ElevatorDoorNode, method), h))
    h.configure_door_based_frame()
    return h


def run(bag, profile, output):
    metadata = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    t0 = metadata['starting_time']['nanoseconds_since_epoch']/1e9
    params = yaml.safe_load(profile.read_text())['elevator_door_node']['ros__parameters']
    models = {name: harness(params, offset) for name, offset in
              [('before', 0.), ('after', params['door_inside_plane_offset_m'])]}
    counts = {name: {w: Counter() for w in ['outside_closed', 'outside_open', 'inside_closed', 'inside_open']}
              for name in models}
    windows = dict(outside_closed=(1460, 1490), outside_open=(1503, 1507),
                   inside_closed=(1527, 1535), inside_open=(1540, 1545))
    gates = {name: LiftCycle(wait_timeout=180., exit_door_after_stop=True)
             for name in models}
    gate_history = {name: [] for name in models}
    confirmations = {name: [] for name in models}
    armed = False
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = ['/scan3', '/amcl_pose', '/elevator_door_state', '/elevator_imu_monitor/state']
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    reader.seek(int((t0+1440)*1e9))
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp/1e9-t0
        if t > 1545:
            break
        if t >= 1519.838758 and not armed:
            for gate in gates.values():
                gate.arm(1519.838758, t0+1519.838758)
            armed = True
        msg = deserialize_message(data, types[topic])
        if topic == '/scan3':
            for h in models.values():
                h.latest_scan = msg
        elif topic == '/amcl_pose':
            p = msg.pose.pose
            q = p.orientation
            for h in models.values():
                h.robot_x, h.robot_y = p.position.x, p.position.y
                h.robot_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        elif topic == '/elevator_imu_monitor/state' and armed:
            packet = json.loads(msg.data)
            for gate in gates.values():
                gate.receive(packet, t, t0+t)
        elif topic == '/elevator_door_state':
            fields = dict(x.split('=', 1) for x in msg.data.split(',')[1:])
            valid = fields['inputs_valid'] == '1'
            health = {k: dict(valid=valid, state=fields[k+'_health'],
                             receipt_age_sec=float(fields[k+'_age']),
                             stamp_age_sec=float(fields[k+'_stamp_age']),
                             stamp_sec=float(fields[k+'_stamp_ros'])) for k in ['scan', 'pose']}
            for name, h in models.items():
                h.input_health = lambda: health
                with patch('elevator_space_navigation.elevator_door_node.time.monotonic', return_value=t):
                    h.update_door_state()
                for window, (a, b) in windows.items():
                    if a <= t <= b:
                        counts[name][window][h.door_raw_state] += 1
                if armed:
                    if h.door_confirmed_closed and not confirmations[name]:
                        confirmations[name].append(t)
                    gates[name].tick(t, t0+t, closed=h.door_confirmed_closed,
                                     opened=h.door_confirmed_open, door_observed_at=t)
        if armed:
            for name, gate in gates.items():
                if not gate_history[name] or gate_history[name][-1]['phase'] != gate.phase:
                    gate_history[name].append(dict(t=t, phase=gate.phase, reason=gate.reason))
    result = dict(bag=str(bag), method='Production door classifier + confirmation callback and LiftCycle, with recorded scan/pose receipts and recorded input health. No ROS context, publishers, playback, or motion. Offline counterfactual, not full Nav2/AMCL execution.',
                  offset_m=params['door_inside_plane_offset_m'], windows=windows,
                  state_counts=counts, first_confirmed_closed_after_boarding=confirmations,
                  gate_history=gate_history,
                  final_gate={name: gate.snapshot() for name, gate in gates.items()})
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    assert not confirmations['before']
    assert confirmations['after'] and confirmations['after'][0] < 1527.687239
    assert gates['after'].phase == 'WAIT_DESTINATION'
    assert gates['before'].phase == 'WAIT_CLOSE'
    for window in ['outside_closed', 'outside_open']:
        assert counts['before'][window] == counts['after'][window]
    assert counts['after']['inside_closed']['CLOSED'] > 70
    assert counts['after']['inside_closed']['OPEN'] == 0
    assert counts['after']['inside_open']['OPEN'] == counts['before']['inside_open']['OPEN']
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.bag, args.profile, args.output)
