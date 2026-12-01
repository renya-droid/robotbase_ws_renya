"""Read original MCAP files offline and summarize the day's elevator trials.

Does not initialize ROS/DDS or replay messages. Requires rosbag2_py.
"""
from collections import Counter, defaultdict
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
BAGS = Path('/home/koko-chan-nuc/rosbag2_data')
JST = timezone(timedelta(hours=9))


def clock(ns):
    return datetime.fromtimestamp(ns / 1e9, JST).isoformat(timespec='milliseconds')


def analyze(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    meta = reader.get_metadata()
    start = meta.starting_time.nanoseconds
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    selected = {name: get_message(typ) for name, typ in topics.items()
                if (name.startswith('/elevator') and typ in
                    ('std_msgs/msg/String', 'std_msgs/msg/Bool'))
                or name in ('/rosout', '/elevator_navigation_goal')}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(selected)))
    counts, records, logs = Counter(), [], []
    while reader.has_next():
        topic, data, ns = reader.read_next()
        msg = deserialize_message(data, selected[topic])
        counts[topic] += 1
        if topic == '/rosout':
            if 'elevator' not in msg.name.lower():
                continue
            value = dict(message_to_ordereddict(msg))
        else:
            value = msg.data if hasattr(msg, 'data') else dict(message_to_ordereddict(msg))
            if isinstance(value, str):
                try:
                    value = json.loads(value)
                except json.JSONDecodeError:
                    pass
        row = dict(t=(ns-start)/1e9, jst=clock(ns), topic=topic, value=value)
        records.append(row)
        if topic == '/rosout':
            logs.append(row)
    events = [r for r in records if r['topic'] == '/elevator_safety_events']
    states = [r for r in records if r['topic'] == '/elevator_entry_state']
    phase = None
    transitions = []
    door_by_phase = defaultdict(Counter)
    state_reasons = defaultdict(Counter)
    for r in records:
        if r['topic'] == '/elevator_entry_state':
            p = r['value']
            key = (p.get('phase'), p.get('reason'))
            if key != phase:
                transitions.append(dict(t=r['t'], jst=r['jst'], phase=key[0], reason=key[1]))
                phase = key
            state_reasons[str(p.get('phase'))][str(p.get('reason'))] += 1
        elif r['topic'] == '/elevator_door_state':
            door_by_phase[str(phase[0] if phase else None)][r['value'].split(',')[0]] += 1
    imu_transitions = []
    last_imu = None
    for r in records:
        if r['topic'] != '/elevator_imu_monitor/state':
            continue
        value = r['value']
        state = value.get('state')
        if state != last_imu:
            imu_transitions.append(dict(t=r['t'], jst=r['jst'], state=state))
            last_imu = state
    bag_files = list(path.glob('*.mcap'))
    identity = []
    for p in bag_files:
        with p.open('rb') as stream:
            digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        identity.append(dict(path=str(p), size=p.stat().st_size, sha256=digest))
    summary = dict(path=str(path), start=clock(start),
                   end=clock(start+meta.duration.nanoseconds),
                   duration_sec=meta.duration.nanoseconds/1e9,
                   total_messages=meta.message_count,
                   topic_message_counts={t.topic_metadata.name: t.message_count
                                         for t in meta.topics_with_message_count},
                   decoded_counts=dict(counts), files=identity,
                   event_counts=dict(Counter(r['value']['event'] for r in events)),
                   events=events, state_transitions=transitions,
                   state_reasons={k: dict(v) for k, v in state_reasons.items()},
                   door_by_phase={k: dict(v) for k, v in door_by_phase.items()},
                   imu_transitions=imu_transitions,
                   final_state=states[-1] if states else None,
                   last_phase_event=next((r for r in reversed(events)
                                          if r['value']['event'] == 'phase_transition'), None),
                   elevator_log_count=len(logs))
    return summary, records


def main():
    all_summaries = []
    for i, path in enumerate(sorted(p for p in BAGS.iterdir()
                                    if p.is_dir() and p.name.startswith('1129'))):
        summary, records = analyze(path)
        stem = 'bag_%02d' % i
        (ROOT / (stem + '_records.json')).write_text(
            json.dumps(records, ensure_ascii=False, indent=2) + '\n')
        summary['records_file'] = stem + '_records.json'
        all_summaries.append(summary)
        print(path.name, summary['start'], 'events', len(summary['events']),
              'final', summary['final_state']['value']['phase']
              if summary['final_state'] else None, flush=True)
    all_summaries.sort(key=lambda s: s['start'])
    (ROOT / 'summary.json').write_text(
        json.dumps(all_summaries, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
