"""Check the moved wait point and replay the scan that interrupted approach."""
import json
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
sys.path.insert(0, str(ROOT / 'workspace/src/elevator_space_navigation'))
from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff


def main():
    manifest = json.loads(Path('/home/koko-chan-nuc/kuwa_ws2/records/runs/run_7chsc2e7/manifest.json').read_text())
    bank_name = '/home/koko-chan-nuc/kuwa_ws2/config/profiles/current_2cars/bank.yaml'
    elevators = manifest['files'][bank_name]['yaml']['elevators']
    records = json.loads((ROOT.parent / '1204_3/records.json').read_text())
    event = next(r['value'] for r in records if r['topic'] == '/elevator_safety_events'
                 and r['value']['event'] == 'bank_yield_requested')
    scan_stamp = event['inputs']['scan']['stamp_sec']
    pose_stamp = event['inputs']['pose']['stamp_sec']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri='/home/koko-chan-nuc/rosbag2_data/1204_3', storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
              if t.name in ('/scan3', '/amcl_pose')}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    selected = {}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, topics[topic])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        target = scan_stamp if topic == '/scan3' else pose_stamp
        if abs(stamp-target) < 1e-6:
            selected[topic] = msg
        if len(selected) == 2:
            break
    assert len(selected) == 2
    m = NS()
    for key, value in manifest['effective_entry'].items():
        setattr(m, key, value)
    m.latest_scan = selected['/scan3']
    pose = selected['/amcl_pose'].pose.pose
    q = pose.orientation
    m.robot_x, m.robot_y = pose.position.x, pose.position.y
    m.robot_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    m.bank_selected, m.bank_approach_open_confirmed = 3, True
    m.bank_selector = NS(elevators={e['id']: e for e in elevators})
    for key, value in m.bank_selector.elevators[3]['parameters'].items():
        setattr(m, key, value)
    m.elevator_polygon = list(zip(m.elevator_polygon_x, m.elevator_polygon_y))
    m.get_logger = lambda: NS(info=lambda _: None, warn=lambda _: None, error=lambda _: None)
    for method in ('configure_door_based_frame', 'world_to_elevator_local',
                   'world_to_map_pixel', 'is_wall_like_on_static_map', 'is_near_wall_on_static_map'):
        setattr(m, method, getattr(ElevatorEntryMapDiff, method).__get__(m))
    m.bank_point_blocks_approach = ElevatorBankLink.bank_point_blocks_approach.__get__(m)
    m.configure_door_based_frame()
    cfg = yaml.safe_load((WORKSPACE/'maps_waypoints/maps/1018.yaml').read_text())
    m.map_img = np.asarray(Image.open(WORKSPACE/'maps_waypoints/maps/1018.pgm'))
    m.height, m.width = m.map_img.shape
    m.resolution, (m.origin_x, m.origin_y, m.origin_yaw) = cfg['resolution'], cfg['origin']
    m.map_wall_threshold = getattr(m, 'map_wall_threshold', 100)
    m.exiting_person_min_points = getattr(m, 'exiting_person_min_points', 6)
    old_points, route_points = [], []
    scan = m.latest_scan
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = m.robot_yaw+scan.angle_min+i*scan.angle_increment
        x, y = m.robot_x+distance*math.cos(angle), m.robot_y+distance*math.sin(angle)
        side, depth = m.world_to_elevator_local(x, y)
        if not (-.85 <= side <= .85 and -1.2 <= depth <= 1.0):
            continue
        if m.is_near_wall_on_static_map(x, y, .15):
            continue
        old_points.append([x, y, side, depth])
        if m.bank_point_blocks_approach(x, y):
            route_points.append([x, y, side, depth])
    old = yaml.safe_load((ROOT/'before/1018_ele.yaml').read_text())['waypoints'][-1]
    new = yaml.safe_load((WORKSPACE/'maps_waypoints/waypoints/1018_ele.yaml').read_text())['waypoints'][-1]
    # Sample the configured footprint on the original occupancy map.
    occupancy = (255.-np.flipud(m.map_img))/255.
    free = occupancy < cfg['free_thresh']
    dx, dy = np.meshgrid(np.linspace(-m.robot_rear_length, m.robot_front_length, 61),
                         np.linspace(-m.robot_right_width, m.robot_left_width, 69))
    c, s = math.cos(new['angle_radians']), math.sin(new['angle_radians'])
    ix = np.floor((new['x']+c*dx-s*dy-m.origin_x)/m.resolution).astype(int)
    iy = np.floor((new['y']+s*dx+c*dy-m.origin_y)/m.resolution).astype(int)
    footprint_clear = bool(np.all(free[iy, ix]))
    spec = importlib.util.spec_from_file_location('elevator_space_navigation.bank_before_approach',
        ROOT/'before/src/elevator_space_navigation/elevator_space_navigation/elevator_bank_ros.py')
    original = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(original)
    old_triggered = original.ElevatorBankLink.bank_dynamic_doorway_occupied(m)
    new_triggered = ElevatorBankLink.bank_dynamic_doorway_occupied(m)
    result = dict(old_wait=old, new_wait=new,
                  moved_m=math.hypot(new['x']-old['x'], new['y']-old['y']),
                  footprint_samples=int(ix.size), footprint_all_free=footprint_clear,
                  scan_stamp=scan_stamp, pose_stamp=pose_stamp,
                  scan_pose=[m.robot_x, m.robot_y, m.robot_yaw],
                  old_doorway_point_count=len(old_points), approach_corridor_point_count=len(route_points),
                  old_guard_triggered=old_triggered, new_guard_triggered=new_triggered,
                  trigger_count=m.exiting_person_min_points,
                  old_points=old_points, approach_corridor_points=route_points)
    (ROOT/'geometry_check.json').write_text(json.dumps(result, indent=2)+'\n')
    assert footprint_clear
    assert old_triggered and not new_triggered
    print({k:v for k,v in result.items() if k not in ('old_points','approach_corridor_points')})


if __name__ == '__main__':
    main()
