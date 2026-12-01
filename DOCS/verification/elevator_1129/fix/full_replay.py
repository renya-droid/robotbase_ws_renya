#!/usr/bin/env python3
"""Compare deployed door logic over a complete bag without ROS publishers."""

import argparse
from collections import Counter
from datetime import datetime, timezone, timedelta
import hashlib
import json
import math
from pathlib import Path
from unittest.mock import patch

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from replay import harness
from elevator_space_navigation.input_health import InputHealth
from elevator_space_navigation.lift_cycle import LiftCycle


def run(bag, profile, output):
    meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    t0 = meta['starting_time']['nanoseconds_since_epoch']/1e9
    cfg = yaml.safe_load(profile.read_text())
    params = cfg['elevator_door_node']['ros__parameters']
    entry = cfg['elevator_entry_map_diff']['ros__parameters']
    models = {name: harness(params, offset) for name, offset in
              [('before', 0.), ('after', params['door_inside_plane_offset_m'])]}
    trackers = {name: InputHealth(params[name+'_timeout_sec'], params[name+'_stamp_timeout_sec'],
                                 params['future_stamp_tolerance_sec'], params['require_header_stamp'])
                for name in ['scan', 'pose']}
    gates = {name: LiftCycle(wait_timeout=entry['lift_wait_timeout_sec'],
                            exit_door_after_stop=entry['lift_exit_door_after_imu_stop'],
                            auto_exit_after_stop_open=entry['lift_auto_exit_after_stop_open'])
             for name in models}
    histories = {name: [] for name in models}
    counts = {name: Counter() for name in ['recorded', *models]}
    windows = dict(outside_closed=(1460, 1490), outside_open=(1503, 1507),
                   inside_closed=(1527, 1535), inside_open=(1540, 1545),
                   after_first_stop=(1536.18733, 1605), yaw_change=(1605, 1623),
                   later_motion=(1640, 1737.8)) if bag.name == '1129-3' else {}
    window_counts = {name: {w: Counter() for w in windows} for name in counts}
    confirmation_runs = {name: [] for name in models}
    previous_confirmed = {name: None for name in models}
    rows = []
    raw_agreement = Counter()
    health_agreement = Counter()
    armed_at = None
    imu_changes = []
    source = Path('/home/koko-chan-nuc/kuwa_ws2')
    expected = json.loads((Path(__file__).parent/'after_sha256.json').read_text())
    for rel, digest in expected.items():
        assert hashlib.sha256((source/rel).read_bytes()).hexdigest() == digest, rel
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = ['/scan3', '/amcl_pose', '/elevator_door_state', '/elevator_imu_monitor/state',
              '/elevator_safety_events']
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))

    def history(t):
        if armed_at is None:
            return
        for name, gate in gates.items():
            state = dict(phase=gate.phase, reason=gate.reason, leg_id=gate.leg_id,
                         exit_door_observed_after_stop=gate.exit_door_observed_after_stop)
            if not histories[name] or any(histories[name][-1][k] != v for k, v in state.items()):
                histories[name].append(dict(t=t, jst=datetime.fromtimestamp(t0+t, timezone(timedelta(hours=9))).isoformat(timespec='milliseconds'), **state))

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp/1e9-t0
        msg = deserialize_message(data, types[topic])
        if topic == '/scan3':
            trackers['scan'].receive(msg, t)
            for h in models.values():
                h.latest_scan = msg
        elif topic == '/amcl_pose':
            trackers['pose'].receive(msg, t)
            p = msg.pose.pose
            q = p.orientation
            for h in models.values():
                h.robot_x, h.robot_y = p.position.x, p.position.y
                h.robot_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        elif topic == '/elevator_safety_events':
            event = json.loads(msg.data)
            if event.get('event') == 'phase_transition' and event.get('phase') == 'WAIT_CLOSE' and armed_at is None:
                armed_at = t
                for gate in gates.values():
                    gate.arm(t, t0+t)
        elif topic == '/elevator_imu_monitor/state':
            packet = json.loads(msg.data)
            if armed_at is not None:
                if not imu_changes or imu_changes[-1][1] != packet['state']:
                    imu_changes.append([t, packet['state']])
                for gate in gates.values():
                    gate.receive(packet, t, t0+t)
        elif topic == '/elevator_door_state':
            fields = dict(x.split('=', 1) for x in msg.data.split(',')[1:])
            recorded = msg.data.split(',')[0]
            counts['recorded'][recorded] += 1
            health = {k: tracker.snapshot(t, t0+t) for k, tracker in trackers.items()}
            valid = all(v['valid'] for v in health.values())
            health_agreement[str(valid == (fields['inputs_valid'] == '1'))] += 1
            row = dict(t=t, recorded=recorded, valid=valid)
            for name, h in models.items():
                h.input_health = lambda: health
                with patch('elevator_space_navigation.elevator_door_node.time.monotonic', return_value=t):
                    h.update_door_state()
                counts[name][h.door_raw_state] += 1
                row[name] = h.door_raw_state
                for w, (a, b) in windows.items():
                    if a <= t <= b:
                        window_counts[name][w][h.door_raw_state] += 1
                confirmation = ('CLOSED' if h.door_confirmed_closed else
                                'OPEN' if h.door_confirmed_open else None)
                if confirmation != previous_confirmed[name]:
                    confirmation_runs[name].append(dict(t=t, confirmed=confirmation))
                    previous_confirmed[name] = confirmation
                row[name+'_confirmed'] = confirmation
                if armed_at is not None:
                    gates[name].tick(t, t0+t, closed=h.door_confirmed_closed,
                                     opened=h.door_confirmed_open, door_observed_at=t)
            for w, (a, b) in windows.items():
                if a <= t <= b:
                    window_counts['recorded'][w][recorded] += 1
            raw_agreement[str(row['before'] == recorded)] += 1
            rows.append(row)
        history(t)
    result = dict(bag=str(bag), duration_s=meta['duration']['nanoseconds']/1e9,
                  start_jst=datetime.fromtimestamp(t0, timezone(timedelta(hours=9))).isoformat(),
                  method='Complete bag, deployed classifier and confirmation callback, input freshness recomputed from original scan/pose receipts and stamps; lift gate armed by recorded boarding transition. Actual source hashes verified. No ROS nodes or robot outputs. Later original motion is held fixed; no hypothetical human floor confirmations are invented.',
                  source_sha256=expected, counts=counts, windows=windows, window_counts=window_counts,
                  original_raw_agreement=raw_agreement, recomputed_health_agreement=health_agreement,
                  armed_at=armed_at, gate_history=histories, imu_changes=imu_changes,
                  confirmation_changes=confirmation_runs,
                  final_gate={name: gate.snapshot() for name, gate in gates.items()} if armed_at is not None else {})
    output.mkdir(parents=True, exist_ok=True)
    (output/(bag.name+'_full_replay.json')).write_text(json.dumps(result, ensure_ascii=False, indent=2))
    (output/(bag.name+'_door_timeline.json')).write_text(json.dumps(rows, ensure_ascii=False))
    print(json.dumps({k: result[k] for k in ['bag', 'counts', 'window_counts', 'original_raw_agreement',
                                           'recomputed_health_agreement', 'gate_history']}, ensure_ascii=False, indent=2))
    if bag.name == '1129-3':
        assert any(h['phase'] == 'WAIT_DESTINATION' and h['t'] < 1540 for h in histories['after'])
        assert not any(h['phase'] == 'WAIT_DESTINATION' for h in histories['before'])
        assert window_counts['after']['inside_closed']['CLOSED'] == 80
        for w in ['outside_closed', 'outside_open', 'inside_open']:
            assert window_counts['after'][w] == window_counts['before'][w]
        draw(result, rows, output)


def draw(result, rows, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    states = {'UNKNOWN': 0, 'BLOCKED': 1, 'CLOSED': 2, 'OPEN': 3}
    phases = {'WAIT_CLOSE': 0, 'WAIT_LIFT_START': 1, 'WAIT_LIFT_STOP': 2,
              'WAIT_DESTINATION': 3, 'READY_EXIT': 4, 'FAULT': -1}
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), layout='constrained',
                             gridspec_kw={'height_ratios': [1, 1, 1.1, 1]})
    for ax, name in zip(axes[:2], ['before', 'after']):
        selected = [r for r in rows if 1495 <= r['t'] <= 1550]
        ax.plot([r['t'] for r in selected], [states[r[name]] for r in selected], lw=1.2)
        confirmed = [r for r in selected if r[name+'_confirmed'] == 'CLOSED']
        ax.scatter([r['t'] for r in confirmed], [2]*len(confirmed), s=6, color='#b84b40', label='Confirmed CLOSED (1 s)')
        ax.set_yticks(range(4), list(states))
        ax.set_title('Original calibration' if name == 'before' else 'Deployed cabin-face correction: +0.21 m', loc='left', fontsize=10)
        ax.set_xlim(1495, 1550)
        ax.legend(loc='lower right', fontsize=8)
        ax.axvline(result['armed_at'], ls='--', color='#666', lw=.8)
    for name, color in [('before', '#777'), ('after', '#247b8a')]:
        hist = result['gate_history'][name]
        t = [x['t'] for x in hist]+[1550.]
        p = [phases.get(x['phase'], -2) for x in hist]
        # Display the first-trip response independently of the later sequence.
        chosen = [(a, b) for a, b in zip(t, p+[p[-1]]) if a <= 1550]
        axes[2].step([x[0] for x in chosen], [x[1] for x in chosen], where='post', label=name, color=color)
    axes[2].set_yticks(range(4), ['Wait closed', 'Wait lift start', 'Moving', 'Wait floor confirmation'])
    axes[2].set_xlim(1495, 1550)
    axes[2].legend(loc='lower right', fontsize=8)
    axes[2].set_xlabel('Seconds from bag start (11:34:52 JST)')
    selected = [r for r in rows if 1519 <= r['t'] <= 1737.8]
    axes[3].plot([r['t'] for r in selected], [states[r['after']] for r in selected], '.', ms=1.5, color='#247b8a')
    axes[3].set_yticks(range(4), list(states))
    axes[3].set_xlim(1519, 1737.8)
    axes[3].axvspan(1605, 1623, color='#d89342', alpha=.2, label='Large yaw change in original data')
    axes[3].set_title('Remaining original recording: corrected door output (motion held fixed)', loc='left', fontsize=10)
    axes[3].legend(loc='lower right', fontsize=8)
    axes[3].set_xlabel('Seconds from bag start')
    for ax in axes:
        ax.grid(alpha=.2)
    fig.suptitle('1129-3 offline replay: first closed-door / lift / stop sequence passes', fontsize=13)
    fig.savefig(output/'changed_door_replay.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.bag, args.profile, args.output)
