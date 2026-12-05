"""Explain the latest 1204_2 elevator entry attempt without ROS/DDS or replay."""
from collections import Counter
from datetime import datetime, timedelta, timezone
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import yaml

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
KUWA = Path('/home/koko-chan-nuc/kuwa_ws2')
BAG = Path('/home/koko-chan-nuc/rosbag2_data/1204_2')
JST = timezone(timedelta(hours=9))


def clock(t):
    return datetime.fromtimestamp(t, JST).isoformat(timespec='milliseconds')


def main():
    spec = importlib.util.spec_from_file_location(
        'day_analysis', WORKSPACE / 'DOCS/verification/elevator_1129/day_review/analyze_day.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    summary, records = module.analyze(BAG)
    (ROOT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    (ROOT / 'records.json').write_text(json.dumps(records, ensure_ascii=False, indent=2) + '\n')
    events = [r['value'] for r in records if r['topic'] == '/elevator_safety_events'
              and r['value']['event'] != 'watchdog_sample']
    began = next(e['stamp_ros'] for e in events if e['phase'] == 'WAIT_ARRIVAL')
    stopped = next(e['stamp_ros'] for e in events if e['event'] == 'stop_requested')
    manifest = json.loads((KUWA / 'records/runs/run_wwgpconc/manifest.json').read_text())
    source_checks = {}
    for relative in (
        'src/elevator_space_navigation/elevator_space_navigation/elevator_bank.py',
        'src/elevator_space_navigation/elevator_space_navigation/elevator_bank_ros.py',
        'src/elevator_space_navigation/elevator_space_navigation/elevator_door_node.py',
        'src/elevator_space_navigation/elevator_space_navigation/elevator_entry_map_diff.py',
    ):
        current = hashlib.sha256((KUWA / relative).read_bytes()).hexdigest()
        source_checks[relative] = dict(current=current, recorded=manifest['source_sha256'].get(relative),
                                       matches=manifest['source_sha256'].get(relative) == current)
    metadata = yaml.safe_load((BAG / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    bag_start = metadata['starting_time']['nanoseconds_since_epoch'] / 1e9
    observations = []
    doors = {}
    for index in (2, 3):
        topic = f'/elevator_bank/door_ev{index}'
        wait = []
        all_rows = [r for r in records if r['topic'] == topic]
        for row in all_rows:
            t = bag_start + row['t']
            if not began <= t <= stopped:
                continue
            fields = row['value'].split(',')
            values = dict(item.split('=', 1) for item in fields[1:] if '=' in item)
            wait.append(dict(t=t, jst=row['jst'], raw=fields[0], **values))
            observations.append((t, index, row['value']))
        confirmed = [r for r in wait if r['confirmed_open'] == '1']
        doors[index] = dict(count=len(wait), raw_counts=dict(Counter(r['raw'] for r in wait)),
                            confirmed_open_count=len(confirmed), confirmed=confirmed,
                            invalid_count=sum(r['inputs_valid'] != '1' for r in wait))
    sys.path.insert(0, str(KUWA / 'src/elevator_space_navigation'))
    from elevator_space_navigation.elevator_bank import ArrivalSelector
    bank_path = str(KUWA / 'config/profiles/current_2cars/bank.yaml')
    bank = manifest['files'][bank_path]['yaml']
    selector = ArrivalSelector(bank['elevators'])
    step = manifest['effective_entry']['main_loop_period_sec']
    # Reconstruct the nominal main-loop schedule from the transition it emitted.
    # Callback execution timestamps themselves are not recorded in this bag.
    stream = [(t, 0, i, msg) for t, i, msg in observations]
    stream += [(began + n * step, 1, None, None)
               for n in range(int((stopped-began) / step) + 1)]
    replay_choices = []
    for t, kind, index, msg in sorted(stream):
        if kind == 0:
            selector.observe(index, msg, t)
        else:
            selected = selector.choose(2.35, 8.05, t)
            if selected is not None:
                replay_choices.append(dict(t=t, selected=selected))
    event_selector = ArrivalSelector(bank['elevators'])
    first_event_selection = None
    for t, index, msg in sorted(observations):
        event_selector.observe(index, msg, t)
        selected = event_selector.choose(2.35, 8.05, t)
        if selected is not None and first_event_selection is None:
            first_event_selection = dict(jst=clock(t), selected=selected)
    findings = dict(bag=str(BAG), waiting_start=clock(began), stop=clock(stopped),
                    wait_sec=stopped-began, doors=doors, source_checks=source_checks,
                    nominal_loop_period_sec=step, nominal_poll_choices=replay_choices,
                    event_driven_first_selection=first_event_selection,
                    callback_tick_times_recorded=False,
                    entry_goal_count=summary['topic_message_counts']['/elevator_navigation_goal'])
    (ROOT / 'findings.json').write_text(json.dumps(findings, ensure_ascii=False, indent=2) + '\n')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/rosout']))
    log_type = get_message('rcl_interfaces/msg/Log')
    logs = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, log_type)
        if (msg.name == 'koko_waypoint_follower'
                or (msg.name == 'elevator_entry_map_diff' and not msg.msg.startswith('SAFETY '))
                or msg.level >= 30):
            t = msg.stamp.sec + msg.stamp.nanosec / 1e9
            logs.append(f'{clock(t)} {msg.name} {msg.level} {msg.msg}')
    (ROOT / 'navigation_logs.txt').write_text('\n'.join(logs) + '\n')
    print(json.dumps(findings, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
