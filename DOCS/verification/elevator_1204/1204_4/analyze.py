"""Inspect the final December 4 bag offline, including the late opening."""
from collections import Counter
from datetime import datetime, timedelta, timezone
import hashlib
import importlib.util
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
KUWA = Path('/home/koko-chan-nuc/kuwa_ws2')
BAG = Path('/home/koko-chan-nuc/rosbag2_data/1204_4')
JST = timezone(timedelta(hours=9))


def main():
    spec = importlib.util.spec_from_file_location(
        'day_analysis', WORKSPACE/'DOCS/verification/elevator_1129/day_review/analyze_day.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    summary, records = module.analyze(BAG)
    events = [r['value'] for r in records if r['topic']=='/elevator_safety_events'
              and r['value']['event']!='watchdog_sample']
    arrival = next(e['stamp_ros'] for e in events if e['event']=='phase_transition'
                   and e.get('previous_phase')=='BANK_APPROACH' and e['phase']=='WAIT_START')
    stop = next(e['stamp_ros'] for e in events if e['event']=='stop_requested')
    doors = {}
    for index in (2, 3):
        waiting = [r for r in records if r['topic']==f'/elevator_bank/door_ev{index}'
                   and arrival<=datetime.fromisoformat(r['jst']).timestamp()<stop]
        doors[index] = dict(count=len(waiting), raw_counts=dict(Counter(
            r['value'].split(',')[0] for r in waiting)),
            confirmed_open_count=sum('confirmed_open=1' in r['value'] for r in waiting),
            invalid_count=sum('inputs_valid=0' in r['value'] for r in waiting),
            confirmed_open_times=[r['jst'] for r in waiting if 'confirmed_open=1' in r['value']])
    states = [r for r in records if r['topic']=='/elevator_entry_state'
              and arrival<=r['value']['stamp_ros']<stop]
    checks = Counter(k for r in states for k,v in r['value']['startup']['checks'].items() if not v)
    manifest = json.loads((KUWA/'records/runs/run_6gra_aa9/manifest.json').read_text())
    hashes = {}
    for relative in (
        'src/elevator_space_navigation/elevator_space_navigation/elevator_bank_ros.py',
        'src/elevator_space_navigation/elevator_space_navigation/motion_watchdog.py',
        'src/elevator_space_navigation/elevator_space_navigation/lift_cycle_ros.py',
    ):
        current = hashlib.sha256((KUWA/relative).read_bytes()).hexdigest()
        hashes[relative] = dict(current=current, recorded=manifest['source_sha256'][relative],
                                matches=current==manifest['source_sha256'][relative])
    findings = dict(bag=str(BAG), arrival=module.clock(round(arrival*1e9)),
                    stop=module.clock(round(stop*1e9)), wait_sec=stop-arrival, events=events,
                    navigation_modes=dict(Counter(e.get('mode') for e in events
                                                  if e['event']=='nav_requested')),
                    doors_while_waiting=doors, failed_startup_checks=dict(checks),
                    source_checks=hashes)
    for name,value in (('summary',summary),('records',records),('findings',findings)):
        (ROOT/f'{name}.json').write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG),storage_id='mcap'),
                rosbag2_py.ConverterOptions('',''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/rosout']))
    log_type=get_message('rcl_interfaces/msg/Log')
    logs=[]
    while reader.has_next():
        _,raw,_=reader.read_next()
        msg=deserialize_message(raw,log_type)
        if msg.name=='koko_waypoint_follower' or (
                msg.name=='elevator_entry_map_diff' and not msg.msg.startswith('SAFETY ')):
            clock=datetime.fromtimestamp(msg.stamp.sec+msg.stamp.nanosec/1e9,JST).isoformat(timespec='milliseconds')
            logs.append(f'{clock} {msg.name} {msg.level} {msg.msg}')
    (ROOT/'navigation_logs.txt').write_text('\n'.join(logs)+'\n')
    print('Approach-to-timeout seconds:',findings['wait_sec'])
    print('Nav modes:',findings['navigation_modes'])
    print('Door counts:',{i:{k:v for k,v in d.items() if k!='confirmed_open_times'} for i,d in doors.items()})
    print('Failed startup checks:',dict(checks))
    print('Source match:',all(h['matches'] for h in hashes.values()))


if __name__=='__main__':
    main()
