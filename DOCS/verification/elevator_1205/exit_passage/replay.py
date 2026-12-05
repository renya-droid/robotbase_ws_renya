"""Run the actual exit passage observer on matched EV3 bag inputs."""
from collections import Counter
from datetime import datetime, timezone, timedelta
import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as NS

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT/'workspace/src/elevator_space_navigation'), str(ROOT.parent/'1205_2')]
from read_mcap import decompress_chunk, records, text_at
from elevator_space_navigation.elevator_door_node import ElevatorDoorNode
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.exit_passage import ExitPassage


def stamp(msg):
    s = msg.header.stamp
    return s.sec+s.nanosec/1e9


def main():
    manifest = json.loads(Path('/home/koko-chan-nuc/kuwa_ws2/records/runs/run_2o2eon14/manifest.json').read_text())
    cfg = next(x['yaml'] for x in manifest['files'].values() if 'elevators' in x['yaml'])
    ev3 = next(c for c in cfg['elevators'] if c['id']==3)
    node = NS(**(manifest['effective_entry'] | ev3['parameters']))
    node.exit_passage_inner_planes_m = [0.,0.,0.,.24]
    node.bank_selected=3
    node.world_to_elevator_local=lambda *p:ElevatorDoorNode.world_to_elevator_local(node,*p)
    node.distance_from_obstacle_to_footprint=lambda *p:ElevatorEntryMapDiff.distance_from_obstacle_to_footprint(node,*p)
    node.get_hokuyo_obstacles=lambda **kw:ElevatorEntryMapDiff.get_hokuyo_obstacles(node,**kw)
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(node.now*1e9)))
    node.inputs_valid=lambda:True
    node.elevator_geometry_valid=True
    node.observation_guard_enabled=False
    ElevatorDoorNode.configure_door_based_frame(node)
    targets={}
    for line in (ROOT.parent/'1205_2/records.jsonl').read_text().splitlines():
        r=json.loads(line)
        if r['topic']=='/elevator_bank/door_ev3' and '16:26:41'<=r['jst'][11:23]<'16:26:56':
            fields=dict(p.split('=',1) for p in r['value'].split(',')[1:])
            targets[r['jst'][11:23]]=(r['value'].split(',')[0], float(fields['scan_stamp_ros']),float(fields['pose_stamp_ros']))
    start=min(t[1] for t in targets.values())-1
    end=max(t[1] for t in targets.values())+1
    samples={}
    schema, channels={},{}
    with Path('/home/koko-chan-nuc/rosbag2_data/1205_2/1205_2_0.mcap').open('rb') as f:
        f.seek(8)
        while header:=f.read(9):
            op, size=struct.unpack('<BQ',header)
            if op!=6:
                f.seek(size,1)
                continue
            buf=f.read(size)
            lo,hi=struct.unpack_from('<QQ',buf)
            if lo/1e9>end:
                break
            for code,data in records(decompress_chunk(buf)):
                if code==3:
                    schema[struct.unpack_from('<H',data)[0]]=text_at(data,2)[0]
                elif code==4:
                    ch,sid=struct.unpack_from('<HH',data)
                    name=text_at(data,4)[0]
                    if name in ('/scan3','/hokuyo_scan','/amcl_pose'):
                        channels[ch]=(name,get_message(schema[sid]))
                elif code==5 and hi/1e9>=start:
                    ch,_,received=struct.unpack_from('<HIQ',data)
                    if ch in channels:
                        name,cls=channels[ch]
                        msg=deserialize_message(bytes(data[22:]),cls)
                        samples.setdefault(name,{})[stamp(msg)]=(received/1e9,msg)
    results=[]
    for when,(raw,scan_t,pose_t) in targets.items():
        now=datetime.fromisoformat('2026-12-05T'+when+'+09:00').timestamp()
        node.now=now
        _,node.latest_scan=samples['/scan3'][scan_t]
        p=samples['/amcl_pose'][pose_t][1].pose.pose
        node.robot_x,node.robot_y=p.position.x,p.position.y
        node.robot_yaw=ElevatorDoorNode.yaw_from_quaternion(p.orientation)
        foot_t=max(t for t,(receipt,_) in samples['/hokuyo_scan'].items() if receipt<=now)
        node.latest_hokuyo_receipt,node.latest_hokuyo_scan=samples['/hokuyo_scan'][foot_t]
        # Production compares receipt age with monotonic time. Replay both in the same clock.
        from unittest.mock import patch
        with patch('time.monotonic',return_value=now):
            try:
                hit,_=ExitPassage.exit_passage_observation(node)
                results.append(dict(jst=when,door=raw,counts=hit))
            except ValueError as exc:
                results.append(dict(jst=when,door=raw,error=str(exc)))
    (ROOT/'replay.json').write_text(json.dumps(results,indent=2)+'\n')
    print(Counter((r['door'],tuple(k for k,v in r.get('counts',{}).items() if v),r.get('error')) for r in results))
    for r in results:
        if r['jst'] in ('16:26:43.752','16:26:47.553','16:26:48.052','16:26:50.952','16:26:51.052','16:26:53.052'):
            print(r)


if __name__=='__main__':main()
