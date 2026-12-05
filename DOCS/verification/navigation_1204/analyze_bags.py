"""Inspect navigation bags offline, without ROS initialization or replay."""
from collections import Counter, defaultdict
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[2]
JST = timezone(timedelta(hours=9))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def analyze(name):
    path = Path('/home/koko-chan-nuc/rosbag2_data') / name
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    chosen = {'/rosout', '/tf', '/tf_static', '/scan3', '/map', '/amcl_pose',
              '/navigate_to_pose/_action/status', '/follow_path/_action/status'}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(chosen & topics.keys())))
    types = {t: get_message(topics[t]) for t in chosen & topics.keys()}
    result = dict(bag=str(path), logs=[], tf=defaultdict(list), static=[], scans=[],
                  poses=[], maps=[], statuses=[])
    for_file = {}
    while reader.has_next():
        topic, data, ns = reader.read_next()
        msg = deserialize_message(data, types[topic])
        time = ns / 1e9
        if topic == '/rosout':
            result['logs'].append(dict(t=time, stamp=seconds(msg.stamp), name=msg.name,
                                       level=msg.level, msg=msg.msg))
        elif topic in ('/tf', '/tf_static'):
            for tf in msg.transforms:
                row = dict(t=time, stamp=seconds(tf.header.stamp),
                           xyz=[tf.transform.translation.x, tf.transform.translation.y,
                                tf.transform.translation.z],
                           quat=[tf.transform.rotation.x, tf.transform.rotation.y,
                                 tf.transform.rotation.z, tf.transform.rotation.w])
                key = tf.header.frame_id + ' -> ' + tf.child_frame_id
                if topic == '/tf_static':
                    result['static'].append(dict(edge=key, **row))
                elif tf.header.frame_id in ('map', 'robot/odom'):
                    result['tf'][key].append(row)
        elif topic == '/scan3':
            result['scans'].append(dict(t=time, stamp=seconds(msg.header.stamp),
                                        frame=msg.header.frame_id))
        elif topic == '/amcl_pose':
            result['poses'].append(dict(t=time, stamp=seconds(msg.header.stamp),
                                        x=msg.pose.pose.position.x, y=msg.pose.pose.position.y,
                                        covariance=list(msg.pose.covariance)))
        elif topic.endswith('/status'):
            result['statuses'].append(dict(t=time, topic=topic,
                                           statuses=[s.status for s in msg.status_list]))
        elif topic == '/map':
            cells = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
            cfg = yaml.safe_load((WORKSPACE / 'maps_waypoints/maps/1018.yaml').read_text())
            pixels = np.asarray(Image.open(WORKSPACE / 'maps_waypoints/maps' / cfg['image']))
            pixels = np.flipud(pixels)
            occupancy = (255. - pixels) / 255.
            expected = np.where(occupancy > cfg['occupied_thresh'], 100,
                                np.where(occupancy < cfg['free_thresh'], 0, -1)).astype(np.int8)
            waypoints = yaml.safe_load((WORKSPACE / 'maps_waypoints/waypoints/1018_ele.yaml').read_text())['waypoints']
            checks = []
            for wp in waypoints:
                x = int((wp['x'] - msg.info.origin.position.x) / msg.info.resolution)
                y = int((wp['y'] - msg.info.origin.position.y) / msg.info.resolution)
                inside = 0 <= x < msg.info.width and 0 <= y < msg.info.height
                checks.append(dict(number=wp['number'], x=wp['x'], y=wp['y'],
                                   cell=int(cells[y, x]) if inside else None))
            result['maps'].append(dict(t=time, frame=msg.header.frame_id,
                                       size=[msg.info.width, msg.info.height],
                                       resolution=msg.info.resolution,
                                       origin=[msg.info.origin.position.x, msg.info.origin.position.y],
                                       matches_1018_cells=bool(cells.shape == expected.shape and np.array_equal(cells, expected)),
                                       waypoints=checks))
    for p in path.glob('*.mcap'):
        with p.open('rb') as stream:
            for_file[p.name] = dict(size=p.stat().st_size, sha256=hashlib.file_digest(stream, 'sha256').hexdigest())
    result['files'] = for_file
    (ROOT / f'{name}.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    lines = []
    for log in result['logs']:
        if 'waypoint' in log['name'] or log['level'] >= 30:
            clock = datetime.fromtimestamp(log['stamp'], JST).isoformat(timespec='milliseconds')
            lines.append(f"{clock} {log['name']} {log['level']} {log['msg']}")
    (ROOT / f'{name}_logs.txt').write_text('\n'.join(lines) + '\n')
    print(name, 'maps', result['maps'], flush=True)
    for edge, rows in result['tf'].items():
        gaps = np.diff([r['t'] for r in rows])
        offsets = [r['stamp'] - r['t'] for r in rows]
        print(edge, 'count', len(rows), 'max gap', max(gaps, default=0),
              'stamp offset percentiles', np.percentile(offsets, [0, 50, 100]).tolist(), flush=True)
    print('log counts', Counter((r['name'], r['level']) for r in result['logs']), flush=True)


if __name__ == '__main__':
    for name in ('1204', '1204_1'):
        analyze(name)
