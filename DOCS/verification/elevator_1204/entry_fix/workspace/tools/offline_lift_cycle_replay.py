#!/usr/bin/env python3
"""Read MCAP into passive lift gates. Never initializes ROS, DDS or publishers.

Uses recorded successful entry and subsequent odometry stop evidence. Ends at
the first exit authorization or five seconds after the first recorded IMU stop.
This checks exit preparation only, not Nav2, localization or physical safety.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import threading

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/elevator_space_navigation'))
from elevator_space_navigation.lift_cycle import LiftCycle
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink


def replay(bag, cfg, *, new_mode, mask_closed=False, mask_open=False, automatic=True):
    gate = LiftCycle(freshness=cfg.get('lift_imu_freshness_sec', 1.5),
                     wait_timeout=cfg.get('lift_wait_timeout_sec', 120.),
                     min_motion=cfg.get('lift_min_motion_sec', 2.),
                     stop_hold=cfg.get('lift_stop_hold_sec', 1.),
                     exit_door_after_stop=True, auto_exit_after_stop_open=automatic,
                     start_after_body_stop=new_mode)
    body = LiftCycleLink()  # Passive odometry methods only; no Node constructor.
    body.lift_body_lock = threading.RLock()
    body.lift_body_quiet_at = body.lift_body_received = body.lift_body_stamp = None
    body.lift_body_stop_hold_sec = cfg.get('lift_body_stop_hold_sec', .5)
    now = 0.
    body.lift_times = lambda: (now, now)
    door = dict(opened=False, closed=False, door_observed_at=None, door_sample_stamp_ros=None)
    boarded = moving = authorized = False
    first_stop = entry_at = None
    transitions = []
    masked = 0

    def tick(t):
        nonlocal authorized
        context = dict(door)
        if context['door_observed_at'] is None or t-context['door_observed_at'] > gate.freshness:
            context.update(opened=False, closed=False)
        gate.tick(t, t, **context)
        if not transitions or transitions[-1]['phase'] != gate.phase:
            transitions.append(dict(t=t, phase=gate.phase, reason=gate.reason))
        authorized |= gate.can_exit(t, t) and context['opened']

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[
        '/elevator_safety_events', '/elevator_door_state', '/elevator_imu_monitor/state', '/odom']))
    next_tick = None
    while reader.has_next():
        topic, data, stamp_ns = reader.read_next()
        event_at = stamp_ns/1e9
        if next_tick is None:
            next_tick = event_at
        while next_tick < event_at:
            now = next_tick
            if boarded and not gate.active and body.lift_body_stopped(now, now):
                gate.arm(now, now)
            tick(now)
            next_tick += .1
        now = event_at
        if topic == '/odom':
            body.lift_odom_callback(deserialize_message(data, Odometry))
        else:
            payload = deserialize_message(data, String).data
            if topic == '/elevator_safety_events':
                p = json.loads(payload)
                if (not boarded and p.get('event') == 'nav_terminal_result'
                        and p.get('phase') == 'ENTERING' and p.get('result_status') == 4
                        and p.get('doorway_region') == 'INSIDE'
                        and all(p.get('inputs', {}).get(k, {}).get('valid') is True for k in ('scan', 'pose'))):
                    boarded = True
                    entry_at = now
                    body.reset_lift_body_quiet()
            elif topic == '/elevator_imu_monitor/state':
                p = json.loads(payload)
                gate.receive(p, now, now)
                if gate.active and p.get('state', '').endswith(('_ACCELERATING_ESTIMATED', '_CRUISING_ESTIMATED')):
                    moving = True
                if moving and first_stop is None and p.get('state') == 'STOPPED_ESTIMATED':
                    first_stop = now
            else:
                fields = payload.split(',')
                values = dict(field.split('=', 1) for field in fields[1:] if '=' in field)
                valid = values.get('inputs_valid') == '1'
                closed = valid and fields[0] == 'CLOSED' and values.get('confirmed_closed') == '1'
                opened = valid and fields[0] == 'OPEN' and values.get('confirmed_open') == '1'
                if mask_closed and closed and gate.active:
                    masked += 1
                stamps = []
                for key in ('scan_stamp_ros', 'pose_stamp_ros'):
                    try:
                        value = float(values.get(key, ''))
                        if math.isfinite(value): stamps.append(value)
                    except ValueError:
                        pass
                door = dict(opened=opened and not mask_open, closed=closed and not mask_closed,
                            door_observed_at=now,
                            door_sample_stamp_ros=min(stamps) if len(stamps) == 2 else None)
        tick(now)
        if authorized or gate.phase == 'FAULT' or (first_stop is not None and now-first_stop >= 5.):
            break
    return dict(new_mode=new_mode, mask_closed=mask_closed, mask_open=mask_open,
                automatic=automatic, entry_at=entry_at, masked_closed_observations=masked,
                exit_preparation_authorized=authorized, transitions=transitions, final=gate.snapshot())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--profile', type=Path, default=ROOT/'config/profiles/nakanoshima/entry.local.yaml')
    args = parser.parse_args()
    cfg = yaml.safe_load(args.profile.read_text())['elevator_entry_map_diff']['ros__parameters']
    scenarios = [dict(new_mode=True), dict(new_mode=True, mask_closed=True),
                 dict(new_mode=False, mask_closed=True),
                 dict(new_mode=True, mask_closed=True, automatic=False),
                 dict(new_mode=True, mask_closed=True, mask_open=True)]
    print(json.dumps([replay(args.bag, cfg, **s) for s in scenarios], indent=2))


if __name__ == '__main__':
    main()
