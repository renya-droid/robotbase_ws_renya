"""Read elevator diagnostic messages offline without starting ROS or DDS."""
import argparse
from collections import Counter
from datetime import datetime, timezone, timedelta
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict


def run(path, output):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    meta = reader.get_metadata()
    start = meta.starting_time.nanoseconds
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    selected = {name: get_message(typ) for name, typ in topics.items()
                if (name.startswith('/elevator') and typ in ('std_msgs/msg/String', 'std_msgs/msg/Bool'))
                or name in ('/rosout', '/parameter_events', '/initialpose', '/elevator_navigation_goal')}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(selected)))
    rows, counts = [], Counter()
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg = deserialize_message(data, selected[topic])
        counts[topic] += 1
        value = msg.data if hasattr(msg, 'data') else message_to_ordereddict(msg)
        rows.append(dict(t=(stamp-start)/1e9,
                         jst=datetime.fromtimestamp(stamp/1e9, timezone(timedelta(hours=9))).isoformat(timespec='milliseconds'),
                         topic=topic, value=value))
    result = dict(path=str(path), start_ns=start, duration_sec=meta.duration.nanoseconds/1e9,
                  topics=topics, counts=dict(counts), rows=rows)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print(path, 'duration', result['duration_sec'], 'counts', dict(counts))
    for topic in ('/elevator_entry_state', '/elevator_safety_events', '/elevator_manual_command', '/elevator_experiment_result'):
        values = [r for r in rows if r['topic'] == topic]
        print(topic, 'first', values[:1], 'last', values[-1:])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    run(args.bag, args.output)
