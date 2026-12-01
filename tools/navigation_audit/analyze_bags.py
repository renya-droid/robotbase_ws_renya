#!/usr/bin/env python3
"""Read original MCAPs without ROS publishers; emit timing and stationary evidence."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def intervals(rows, start, end):
    a = np.array([r for r in rows if start <= r[0] <= end])
    if len(a) < 2:
        return dict(count=len(a))
    return dict(count=len(a), receive_dt=np.quantile(np.diff(a[:, 0]), [0.5, .95, 1]).tolist(),
                stamp_dt=np.quantile(np.diff(a[:, 1]), [0, .5, .95, 1]).tolist(),
                receive_minus_stamp=np.quantile(a[:, 0]-a[:, 1], [0, .5, .95, 1]).tolist())


def analyze(bag, output):
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    t0 = metadata['starting_time']['nanoseconds_since_epoch'] / 1e9
    duration = metadata['duration']['nanoseconds'] / 1e9
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = ['/tf', '/tf_static', '/scan3', '/imu', '/odom', '/odom/filtered',
              '/rosout', '/map', '/initialpose', '/parameter_events']
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    rows, logs, maps, events, initial, static = defaultdict(list), [], [], [], [], []
    while reader.has_next():
        topic, data, received = reader.read_next()
        msg = deserialize_message(data, types[topic])
        t = received / 1e9 - t0
        if topic == '/tf':
            for tr in msg.transforms:
                rows[tr.header.frame_id+'->'+tr.child_frame_id].append(
                    [t, seconds(tr.header.stamp)-t0, yaw(tr.transform.rotation)])
        elif topic in ['/imu', '/scan3', '/odom', '/odom/filtered']:
            row = [t, seconds(msg.header.stamp)-t0]
            if topic == '/imu':
                row += [msg.angular_velocity.z, yaw(msg.orientation),
                        msg.angular_velocity_covariance[8], msg.orientation_covariance[8]]
            elif topic in ['/odom', '/odom/filtered']:
                p, v = msg.pose.pose, msg.twist.twist
                row += [p.position.x, p.position.y, yaw(p.orientation), v.linear.x, v.angular.z,
                        msg.twist.covariance[35], msg.pose.covariance[35]]
            rows[topic].append(row)
        elif topic == '/rosout':
            logs.append([t, msg.name, msg.msg])
        elif topic == '/map':
            maps.append(dict(t=t, width=msg.info.width, height=msg.info.height,
                             resolution=msg.info.resolution,
                             origin=[msg.info.origin.position.x, msg.info.origin.position.y],
                             sha256=hashlib.sha256(memoryview(msg.data).cast('B')).hexdigest()))
        elif topic == '/initialpose':
            p = msg.pose.pose
            initial.append([t, p.position.x, p.position.y, math.degrees(yaw(p.orientation))])
        elif topic == '/tf_static':
            static += [[tr.header.frame_id, tr.child_frame_id,
                        [tr.transform.rotation.x, tr.transform.rotation.y,
                         tr.transform.rotation.z, tr.transform.rotation.w]] for tr in msg.transforms]
        else:
            events.append([t, msg.node, [(p.name, str(p.value)) for p in
                           [*msg.new_parameters, *msg.changed_parameters]]])
    windows = [(0, duration), (570, 590), (590, 600), (600, 620), (1290, 1315)]
    timing = {topic: {f'{a}-{b}': intervals(r, a, b) for a, b in windows} for topic, r in rows.items()}
    stationary = []
    wheel = np.array(rows['/odom'])
    mask = (np.abs(wheel[:, 5]) < 0.001) & (np.abs(wheel[:, 6]) < 0.001)
    changes = np.diff(np.r_[False, mask, False].astype(int))
    for a, b in zip(np.where(changes == 1)[0], np.where(changes == -1)[0]):
        start, end = wheel[a, 0], wheel[b-1, 0]
        if end-start < 30:
            continue
        entry = dict(start=start, end=end, duration=end-start,
                     wheel_xy_range=np.ptp(wheel[a:b, 2:4], axis=0).tolist(),
                     wheel_yaw_deg=float(np.degrees(np.unwrap(wheel[a:b, 4])[-1]-wheel[a, 4])))
        for topic in ['/imu', '/odom/filtered', 'robot/odom->robot/base_footprint']:
            r = np.array([r for r in rows[topic] if start <= r[0] <= end])
            if len(r) < 2:
                continue
            yaw_col = 3 if topic == '/imu' else 4 if topic == '/odom/filtered' else 2
            entry[topic] = dict(yaw_change_deg=float(np.degrees(np.unwrap(r[:, yaw_col])[-1]-r[0, yaw_col])),
                               timing=intervals(r.tolist(), start, end))
            if topic == '/imu':
                entry[topic].update(mean_wz=float(r[:, 2].mean()),
                                   integral_wz_deg=float(np.degrees(np.trapz(r[:, 2], r[:, 1]))),
                                   covariance_wz=np.unique(r[:, 4]).tolist(),
                                   covariance_yaw=np.unique(r[:, 5]).tolist())
        stationary.append(entry)
    interesting = [r for r in logs if (570 <= r[0] <= 615 or 1290 <= r[0] <= 1320)
                   and any(s in r[2].lower() for s in [
                       'queue', 'transform', 'extrapol', 'map', 'heartbeat', 'bond',
                       'wp:', 'aborted', 'skip', 'reference', 'configure', 'activat'])]
    reference = [r for r in logs if ('reference' in r[1] or 'reference' in r[2].lower())
                 and any(s in r[2].lower() for s in ['start', 'launch', 'activat', 'ready'])]
    summary = dict(bag=str(bag), start_epoch=t0, duration=duration, maps=maps, initial=initial,
                   timing=timing, stationary=stationary, reference_events=reference[:60],
                   queue_full_counts=dict(Counter(r[1] for r in logs if 'queue is full' in r[2])),
                   events=events, static=static, incident_logs=interesting)
    # Explicit 220 s window reported in the second run, using original messages.
    exact_window = {}
    for topic, yaw_col in [('/odom', 4), ('/odom/filtered', 4), ('/imu', 3),
                           ('robot/odom->robot/base_footprint', 2)]:
        r = np.array([r for r in rows[topic] if 1310 <= r[0] <= 1530])
        if len(r) < 2:
            continue
        exact_window[topic] = dict(count=len(r), yaw_change_deg=float(np.degrees(
            np.unwrap(r[:, yaw_col])[-1]-r[0, yaw_col])))
        if topic == '/imu':
            exact_window[topic]['integral_wz_deg'] = float(np.degrees(np.trapz(r[:, 2], r[:, 1])))
            exact_window[topic]['mean_wz'] = float(r[:, 2].mean())
        elif topic == '/odom':
            exact_window[topic]['xy_range'] = np.ptp(r[:, 2:4], axis=0).tolist()
    summary['window_1310_1530'] = exact_window
    output.mkdir(parents=True, exist_ok=True)
    (output / (bag.name+'.json')).write_text(json.dumps(summary, indent=2))
    lines = [f'{bag.name}: bag-relative seconds; read-only deserialization; no ROS publishers',
             f'start_epoch={t0}; duration={duration:.3f}', 'MAPS '+json.dumps(maps),
             'INITIAL '+json.dumps(initial), 'STATIONARY '+json.dumps(stationary, indent=2),
             'TIMING '+json.dumps(timing, indent=2), 'REFERENCE '+json.dumps(reference[:60], indent=2),
             'PARAMETER_EVENTS '+json.dumps(events, indent=2), 'INCIDENT LOGS']
    lines.insert(-1, 'WINDOW_1310_1530 '+json.dumps(exact_window, indent=2))
    lines += [f'{t:.3f} {name}: {message}' for t, name, message in interesting]
    (output / (bag.name+'.txt')).write_text('\n'.join(lines)+'\n')
    print(bag.name, 'stationary', [(round(e['start'], 1), round(e['duration'], 1)) for e in stationary],
          'maps', [round(e['t'], 2) for e in maps])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bags', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    for bag in args.bags:
        analyze(bag, args.output)
