"""Evaluate recorded cabin observations using production predicates, no ROS node."""
import ast
import inspect
import json
import math
from pathlib import Path
import sys
import types

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'workspace/src/elevator_space_navigation'))
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.post_entry_update import PostEntryUpdate
import elevator_space_navigation.elevator_entry_map_diff as entry_module


def main():
    manifest=json.loads(Path('/home/koko-chan-nuc/kuwa_ws2/records/runs/run_yoagbmdg/manifest.json').read_text())
    params=dict(manifest['effective_entry'])
    for item in manifest['files'].values():
        cfg=item.get('yaml',{})
        if 'elevators' in cfg:
            params.update(next(e for e in cfg['elevators'] if e['id']==3)['parameters'])
    n=types.SimpleNamespace()
    for c in (ElevatorEntryMapDiff,PostEntryUpdate):
        for name,value in c.__dict__.items():
            if isinstance(value,staticmethod):setattr(n,name,value.__func__)
            elif inspect.isfunction(value) and name!='__init__':setattr(n,name,types.MethodType(value,n))
    tree=ast.parse(inspect.getsource(ElevatorEntryMapDiff))
    for call in ast.walk(tree):
        if isinstance(call,ast.Call) and isinstance(call.func,ast.Attribute) and call.func.attr=='declare_parameter' and len(call.args)>1:
            try:key,value=ast.literal_eval(call.args[0]),ast.literal_eval(call.args[1])
            except (ValueError,TypeError):continue
            setattr(n,key,value)
    for key,value in params.items():setattr(n,key,value)
    n.observation_guard_enabled=False
    n.operation_phase='WAIT_BOARD_STOP'
    n.post_entry_arrival_ros=1796451667.102
    n.post_entry_previous_goal=(-1.3742796785821367,7.11627929135963)
    n.post_entry_update_min_distance_m=.3
    n.post_entry_update_max_distance_m=.6
    n.post_entry_update_min_score_gain=.5
    n.elevator_polygon=list(zip(n.elevator_polygon_x,n.elevator_polygon_y))
    n.get_logger=lambda:types.SimpleNamespace(info=lambda *a:None,warn=lambda *a:None,error=lambda *a:None)
    n.get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=round(n.now*1e9)))
    n.publish_status=n.print_score_grid=n.publish_score_markers=lambda *a:None
    n.publish_entry_state=lambda:None
    n.load_map();n.configure_door_based_frame()
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri='/home/koko-chan-nuc/rosbag2_data/1205',storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    names=['/scan3','/hokuyo_scan','/amcl_pose']
    types_by_name={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in names}
    reader.set_filter(rosbag2_py.StorageFilter(topics=names))
    n.latest_scan=n.latest_hokuyo_scan=None
    due=1796451667.9
    rows=[]
    while reader.has_next():
        topic,raw,ns=reader.read_next();n.now=ns/1e9
        if n.now>1796451670.11:break
        msg=deserialize_message(raw,types_by_name[topic])
        if topic=='/scan3':n.latest_scan=msg
        elif topic=='/hokuyo_scan':n.latest_hokuyo_scan=msg;n.latest_hokuyo_receipt=n.now
        else:
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            n.robot_x,n.robot_y,n.robot_yaw=p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if topic!='/scan3' or n.now<due:continue
        due=n.now+.49
        entry_module.time.monotonic=lambda:n.now
        observation=n.post_entry_observation()
        replacement=n.select_post_entry_goal(observation)
        best=n.candidate_diagnostics['best_goal']
        baseline=n.post_entry_score(n.robot_x,n.robot_y,observation[0])
        choices=[c for c in n.candidate_diagnostics['cells'] if c['type']=='free'
                 and .2<=math.hypot(c['x']-n.robot_x,c['y']-n.robot_y)<=.6
                 and c['score']>=baseline+.5]
        visible=[c for c in choices if n.post_entry_pose_safe(c['x'],c['y'],n.goal_footprint_yaw(),observation)]
        rows.append(dict(stamp=n.now,pose=[n.robot_x,n.robot_y,n.robot_yaw],baseline_score=baseline,
                         replacement=replacement,best=best,nearby_better=len(choices),confirmed_visible=len(visible),visible=visible))
    (ROOT/'replay_candidates.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n')
    for r in rows:print({k:v for k,v in r.items() if k not in ('visible',)})


if __name__=='__main__':main()
