#!/usr/bin/env python3
"""Read recorded preboarding scans into yield detection, without ROS/DDS/actions.

No Node, TransformListener or ActionClient is constructed. This evaluates only
recorded observations and sampled rear clearance, not actual backup execution.
"""
import argparse
from collections import Counter
import json
import math
import numpy as np
from pathlib import Path
import sys
import threading
from types import MethodType, SimpleNamespace as NS

import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/elevator_space_navigation'))
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.exiting_yield import DEFAULTS, DoorApproach, reverse_samples
from elevator_space_navigation.exiting_yield_ros import ExitingYieldLink
from elevator_space_navigation.input_health import InputHealth
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.motion_watchdog import MotionWatchdog
from elevator_space_navigation.yield_odometry import YieldOdometry


def rear_diagnostic(n, evidences):
    """Explain the same sampled corridor checks; never relax their result."""
    dims = (n.robot_front_length, n.robot_rear_length, n.robot_left_width, n.robot_right_width)
    distance, clearance = n.exiting_yield_distance_m, n.exiting_yield_clearance_m
    probes = reverse_samples(*dims, distance, clearance)
    free = np.zeros(len(probes), dtype=bool)
    sensors = []
    for evidence in evidences:
        coverage, details = evidence.coverage(probes, with_details=True)
        free |= coverage == 1
        hits = evidence.points()
        x, y = hits[:, 0], hits[:, 1]
        swept = ((-dims[1]-distance-clearance <= x) & (x <= dims[0]+clearance)
                 & (-dims[3]-clearance <= y) & (y <= dims[2]+clearance))
        current = ((-dims[1] <= x) & (x <= dims[0]) & (-dims[3] <= y) & (y <= dims[2]))
        veto = hits[swept & ~current]
        sensors.append(dict(frame=evidence.scan.header.frame_id,
                            origin_body=evidence.origin.tolist(),
                            range_min=evidence.scan.range_min, range_max=evidence.scan.range_max,
                            angle_min=evidence.scan.angle_min,
                            angle_max=evidence.scan.angle_min+(len(evidence.ranges)-1)*evidence.scan.angle_increment,
                            free_probes=int((coverage == 1).sum()),
                            hit_at_or_before_probes=int((coverage == -1).sum()),
                            unconfirmed_probes=int((coverage == 0).sum()),
                            swept_hits=len(veto), swept_hits_body_examples=veto[:8].tolist()))
        sensors[-1]['coverage_details'] = details
    pose = n.exiting_control_pose()
    c, s = math.cos(pose[2]), math.sin(pose[2])
    world = probes @ np.array([[c, s], [-s, c]]) + pose[:2]
    map_blocked = sum(n.is_wall_like_on_static_map(float(x), float(y), radius=.05) for x, y in world)
    for evidence, sensor in zip(evidences, sensors):
        details = sensor.pop('coverage_details')
        rays = []
        for i in np.flatnonzero(~free)[:16]:
            beam = details['beam_indices'][i]
            value = float(evidence.ranges[beam])
            dx, dy = probes[i]-evidence.origin[:2]
            ray_angle = math.atan2(dy, dx)-evidence.origin[2]
            ray_angle = math.atan2(math.sin(ray_angle), math.cos(ray_angle))
            raw_index = round((ray_angle-evidence.scan.angle_min)/evidence.scan.angle_increment)
            rays.append(dict(probe_body=probes[i].tolist(), beam_index=beam,
                             in_fov=0 <= raw_index < len(evidence.ranges),
                             range_m=value if math.isfinite(value) else str(value),
                             target_distance_m=details['target_distance_m'][i],
                             available=details['available'][i],
                             margin_unconfirmed=details['margin_unconfirmed'][i]))
        sensor['unproven_probe_rays'] = rays
    return dict(probes=len(probes), combined_not_proven_free=int((~free).sum()),
                behind_not_proven_free=int(((~free) & (probes[:, 0] < -dims[1])).sum()),
                not_proven_free_body_examples=probes[~free][:8].tolist(),
                map_blocked_probes=map_blocked, sensors=sensors)


def replay(bag, profile):
    cfg = yaml.safe_load(profile.read_text())['elevator_entry_map_diff']['ros__parameters']
    n = ExitingYieldLink()  # Passive methods only: setup_exiting_yield is never called.
    for k, v in dict(DEFAULTS, **cfg).items(): setattr(n, k, v)
    n.exiting_yield_tf = Buffer()  # In-memory static transforms; no ROS listener.
    now = 0.
    n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(now*1e9)))
    n.lift_times = lambda: (now, now)
    n.input_trackers = {k: InputHealth(cfg.get(k+'_timeout_sec', default),
                                     cfg.get(k+'_stamp_timeout_sec', default))
                        for k, default in (('scan', 1.), ('pose', 2.))}
    n.input_health = lambda: {k: t.snapshot(now, now) for k, t in n.input_trackers.items()}
    n.inputs_valid = lambda: all(t['valid'] for t in n.input_health().values())
    n.lift_body_lock = threading.RLock()
    n.lift_body_quiet_at = n.lift_body_received = n.lift_body_stamp = None
    n.lift_body_stop_hold_sec = .5
    n.exiting_yield_odometry = YieldOdometry()
    n.exiting_yield_body_pose = None
    n.robot_x = n.robot_y = n.robot_yaw = None
    n.latest_scan = n.latest_hokuyo_scan = n.latest_hokuyo_receipt = None
    n.exiting_yield_scene = MethodType(ExitingYieldLink.exiting_yield_scene, n)
    for name in ('lift_odom_callback', '_observe_lift_odom', 'lift_body_stopped', '_lift_body_stopped'):
        setattr(n, name, MethodType(getattr(LiftCycleLink, name), n))
    for name in ('world_to_elevator_local', 'robot_footprint_corners', 'world_to_map_pixel',
                 'is_wall_like_on_static_map', 'is_near_wall_on_static_map'):
        setattr(n, name, MethodType(getattr(ElevatorEntryMapDiff, name), n))
    n.door_center_x = (n.door_left_x+n.door_right_x)*.5
    n.door_center_y = (n.door_left_y+n.door_right_y)*.5
    dx, dy = n.door_right_x-n.door_left_x, n.door_right_y-n.door_left_y
    n.door_width = math.hypot(dx, dy)
    n.door_axis_x, n.door_axis_y = dx/n.door_width, dy/n.door_width
    n.inside_axis_x, n.inside_axis_y = -n.door_axis_y*n.elevator_inside_sign, n.door_axis_x*n.elevator_inside_sign
    map_path = Path(n.map_yaml_path)
    m = yaml.safe_load(map_path.read_text())
    image = Path(m['image']); image = image if image.is_absolute() else map_path.parent/image
    n.map_img = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    if n.map_img is None: raise ValueError('map image is unreadable')
    n.height, n.width = n.map_img.shape
    n.resolution = m['resolution']
    n.origin_x, n.origin_y, n.origin_yaw = m['origin']
    n.map_wall_threshold = 240
    state, door, door_received, last_open = {}, {}, None, None
    detector = DoorApproach(n.exiting_yield_min_points, n.exiting_yield_approach_m,
                            n.exiting_yield_confirm_sec, n.exiting_yield_scan_max_age_sec)
    counts, reasons, events = Counter(), Counter(), []
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[n.scan_topic, n.hokuyo_scan_topic,
        n.pose_topic, n.odom_topic, '/tf_static', '/elevator_entry_state', '/elevator_door_state']))
    while reader.has_next():
        topic, data, at = reader.read_next(); now = at/1e9
        if topic == '/tf_static':
            for transform in deserialize_message(data, TFMessage).transforms:
                n.exiting_yield_tf.set_transform_static(transform, 'bag')
        elif topic == n.pose_topic:
            msg = deserialize_message(data, PoseWithCovarianceStamped)
            n.input_trackers['pose'].receive(msg, now)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            n.robot_x, n.robot_y = p.x, p.y
            n.robot_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        elif topic == n.odom_topic:
            n.lift_odom_callback(deserialize_message(data, Odometry))
        elif topic == '/elevator_entry_state':
            state = json.loads(deserialize_message(data, String).data)
        elif topic == '/elevator_door_state':
            fields = deserialize_message(data, String).data.split(',')
            door = dict(f.split('=', 1) for f in fields[1:] if '=' in f)
            door['state'] = fields[0]; door_received = now
            if fields[0] == 'OPEN' and door.get('confirmed_open') == '1' and door.get('inputs_valid') == '1':
                last_open = now
        elif topic == n.hokuyo_scan_topic:
            n.latest_hokuyo_scan = deserialize_message(data, LaserScan); n.latest_hokuyo_receipt = now
        elif topic == n.scan_topic:
            n.latest_scan = deserialize_message(data, LaserScan)
            n.input_trackers['scan'].receive(n.latest_scan, now)
            counts['scans'] += 1
            if (state.get('phase') != 'WAIT_INITIAL_OPEN' or state.get('enabled') is not True
                    or n.robot_x is None or not n.lift_body_stopped(now, now)
                    or MotionWatchdog.doorway_region(n) != 'OUTSIDE'):
                detector.reset(); continue
            counts['stationary_outside_preboard_scans'] += 1
            try:
                evidences, points = n.exiting_yield_scene(now, now)
            except ValueError as exc:
                reasons[str(exc)] += 1; detector.reset(); continue
            counts['fresh_synchronized_scenes'] += 1
            rear_free = n.exiting_yield_corridor(evidences, n.exiting_yield_distance_m)
            counts['rear_corridor_verified' if rear_free else 'rear_corridor_not_verified'] += 1
            if (last_open is None or now-last_open > 5. or door_received is None
                    or now-door_received > 1. or door.get('inputs_valid') != '1'
                    or door.get('state') not in ('OPEN', 'BLOCKED')):
                detector.reset(); continue
            stamp = n.latest_scan.header.stamp.sec+n.latest_scan.header.stamp.nanosec/1e9
            event = detector.observe(points, stamp, n.exiting_control_pose())
            if event:
                events.append(dict(t=now, rear_free=rear_free,
                                   rear_diagnostic=rear_diagnostic(n, evidences), **event))
                detector.reset()
    return dict(bag=str(bag), profile=str(profile), counts=dict(counts),
                unavailable_reasons=dict(reasons), approach_events=events,
                limitations='No person ground truth or action execution. No ROS initialization or publication.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--profile', type=Path, default=ROOT/'config/profiles/nakanoshima/entry.local.yaml')
    args = parser.parse_args()
    print(json.dumps(replay(args.bag, args.profile), indent=2))
