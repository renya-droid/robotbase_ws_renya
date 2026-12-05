"""Match doors' recorded scan/pose stamps and reproduce the EV3 beam counts."""
from collections import Counter
import json
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from read_mcap import ROOT, decompress_chunk, records, text_at

KUWA = Path('/home/koko-chan-nuc/kuwa_ws2')
sys.path.insert(0, str(KUWA/'src/elevator_space_navigation'))
from elevator_space_navigation.elevator_door_node import ElevatorDoorNode
from elevator_space_navigation.door_plane import observation_plane


def stamped_samples(path, stamps):
    schema, channels, found = {}, {}, {}
    with path.open('rb') as stream:
        limit = path.stat().st_size
        stream.seek(8)
        while stream.tell() + 9 <= limit:
            op, n = struct.unpack('<BQ', stream.read(9))
            if stream.tell() + n > limit:
                break
            if op != 6:
                stream.seek(n, 1)
                continue
            chunk = stream.read(n)
            start, end = struct.unpack_from('<QQ', chunk)
            # Channel definitions may appear in earlier chunks.
            if start/1e9 > max(stamps)+2:
                break
            for code, data in records(decompress_chunk(chunk)):
                if code == 3:
                    schema[struct.unpack_from('<H', data)[0]] = text_at(data, 2)[0]
                elif code == 4:
                    ch, sid = struct.unpack_from('<HH', data)
                    name = text_at(data, 4)[0]
                    if name in ('/scan3', '/amcl_pose'):
                        channels[ch] = (name, get_message(schema[sid]))
                elif code == 5 and end/1e9 >= min(stamps)-1:
                    ch, = struct.unpack_from('<H', data)
                    if ch not in channels:
                        continue
                    name, cls = channels[ch]
                    msg = deserialize_message(bytes(data[22:]), cls)
                    hdr = msg.header.stamp
                    stamp = hdr.sec + hdr.nanosec*1e-9
                    if stamp in stamps:
                        found[name, stamp] = msg
    return found


def ray_details(model, msg):
    px, py = model.world_to_elevator_local(model.robot_x, model.robot_y)
    py -= observation_plane(model, (model.robot_x, model.robot_y))[2]
    side = -1 if py > 0 else 1
    half = model.door_width*.5-model.door_detection_x_margin
    rays = []
    for i, distance in enumerate(msg.ranges):
        if distance == math.inf:
            distance = msg.range_max
        elif not math.isfinite(distance) or not msg.range_min <= distance <= msg.range_max:
            continue
        angle = model.robot_yaw + msg.angle_min + i*msg.angle_increment
        ux, uy = math.cos(angle), math.sin(angle)
        vx = ux*model.door_axis_x + uy*model.door_axis_y
        vy = ux*model.inside_axis_x + uy*model.inside_axis_y
        if abs(vy) < 1e-6:
            continue
        crossing = -py/vy
        across = px + crossing*vx
        if crossing <= 0 or abs(across) > half:
            continue
        depth = side*(py+distance*vy)
        label = ('closed' if abs(depth) <= model.door_closed_band else
                 'open' if depth >= model.door_open_depth else
                 'far_shallow' if depth > 0 else 'near')
        rays.append(dict(beam=i, door_cross_m=across, hit_across_m=px+distance*vx,
                         hit_beyond_m=depth, category=label))
    return rays


def main():
    manifest = json.loads((KUWA/'records/runs/run_2o2eon14/manifest.json').read_text())
    configs = [v['yaml'] for v in manifest['files'].values()]
    bank = next(c for c in configs if 'elevators' in c)
    door = next(c for c in configs if 'elevator_door_node' in c)
    ev3 = next(c for c in bank['elevators'] if c['id'] == 3)
    model = SimpleNamespace(door_detection_x_margin=.12, door_closed_band=.15,
                            door_inside_plane_offset_m=0., door_open_depth=.40,
                            door_min_observation_beams=5, door_open_ratio=.60,
                            door_closed_ratio=.25)
    vars(model).update(door['elevator_door_node']['ros__parameters'])
    vars(model).update(ev3['parameters'])
    model.world_to_elevator_local = lambda x, y: ElevatorDoorNode.world_to_elevator_local(model, x, y)
    ElevatorDoorNode.configure_door_based_frame(model)

    inputs = []
    for line in (ROOT/'records.jsonl').read_text().splitlines():
        r = json.loads(line)
        t = r['jst'][11:23]
        if r['topic'] != '/elevator_bank/door_ev3' or not '16:26:38' <= t < '16:26:56':
            continue
        data = r['value'].split(',')
        f = dict(item.split('=',1) for item in data[1:])
        inputs.append((t, data[0], f))
    stamps = {float(f[k]) for _,_,f in inputs for k in ('scan_stamp_ros','pose_stamp_ros')}
    samples = stamped_samples(Path('/home/koko-chan-nuc/rosbag2_data/1205_2/1205_2_0.mcap'), stamps)
    result = []
    for t, recorded, f in inputs:
        scan = samples['/scan3',float(f['scan_stamp_ros'])]
        pose = samples['/amcl_pose',float(f['pose_stamp_ros'])].pose.pose
        model.robot_x, model.robot_y = pose.position.x, pose.position.y
        model.robot_yaw = ElevatorDoorNode.yaw_from_quaternion(pose.orientation)
        model.latest_scan = scan
        raw, summary = ElevatorDoorNode.classify_door_state(model)
        rays = ray_details(model, scan)
        counts = Counter(r['category'] for r in rays)
        assert (counts['near']+counts['far_shallow'] == summary['blocked']
                and counts['closed'] == summary['closed'] and counts['open'] == summary['open'])
        matched = (recorded == raw and all(int(f[k]) == summary[k]
                   for k in ('observed','open','closed','blocked')))
        model.door_inside_plane_offset_m = .24
        comparison, comparison_counts = ElevatorDoorNode.classify_door_state(model)
        model.door_inside_plane_offset_m = 0.
        result.append(dict(t=t,state=raw,confirmed_open=f['confirmed_open']=='1',
                           matched=matched, counts=dict(counts),rays=rays,
                           comparison_24cm=dict(state=comparison, counts=comparison_counts),
                           pose=[model.robot_x,model.robot_y,model.robot_yaw]))
    (ROOT/'door_rays.json').write_text(json.dumps(result,indent=2)+'\n')
    print('Reproduced',sum(r['matched'] for r in result),'of',len(result),'frames')
    for r in result:
        if ('16:26:44.2'<=r['t']<'16:26:44.9'
                or '16:26:50.5'<=r['t']<'16:26:51.8'
                or r['t'] in ('16:26:41.052','16:26:48.052','16:26:53.052')):
            print({k:v for k,v in r.items() if k!='rays'})


if __name__ == '__main__':
    main()
