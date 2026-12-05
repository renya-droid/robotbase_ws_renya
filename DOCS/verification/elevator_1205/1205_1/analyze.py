"""Read the December 5 recording offline; no ROS node or playback."""
from collections import Counter
from datetime import datetime, timedelta, timezone
import importlib.util
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
WS = ROOT.parents[3]
BAG = Path('/home/koko-chan-nuc/rosbag2_data/1205_1')
JST = timezone(timedelta(hours=9))


def main():
    spec = importlib.util.spec_from_file_location('day_analysis',
        WS/'DOCS/verification/elevator_1129/day_review/analyze_day.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    summary, records = module.analyze(BAG)
    for name, data in (('summary', summary), ('records', records)):
        (ROOT/f'{name}.json').write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')
    events = [r for r in summary['events'] if r['value']['event'] != 'watchdog_sample']
    (ROOT/'events.json').write_text(json.dumps(events, ensure_ascii=False, indent=2)+'\n')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG),storage_id='mcap'),
                rosbag2_py.ConverterOptions('',''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/rosout']))
    cls = get_message('rcl_interfaces/msg/Log')
    logs, warnings = [], Counter()
    while reader.has_next():
        _, raw, ns = reader.read_next()
        msg = deserialize_message(raw, cls)
        if msg.msg.startswith('SAFETY '):
            continue
        if msg.level >= 30:
            warnings[(msg.name,msg.msg)] += 1
        if 'elevator' in msg.name or 'waypoint' in msg.name or msg.level >= 30:
            stamp = datetime.fromtimestamp(ns/1e9,JST).isoformat(timespec='milliseconds')
            logs.append(f'{stamp} {msg.name} {msg.level} {msg.msg}')
    (ROOT/'navigation_logs.txt').write_text('\n'.join(logs)+'\n')
    (ROOT/'warnings.json').write_text(json.dumps([
        dict(node=k[0],message=k[1],count=v) for k,v in warnings.most_common()
    ],ensure_ascii=False,indent=2)+'\n')
    print(summary['start'],summary['end'],summary['event_counts'])
    print('STATE TRANSITIONS',json.dumps(summary['state_transitions'],ensure_ascii=False))
    for r in events:
        value = r['value']
        print(r['jst'],json.dumps(value,ensure_ascii=False))


if __name__=='__main__':
    main()
