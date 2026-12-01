"""Summarize recorded transitions and plot the exit gate without ROS execution."""
from collections import Counter
from datetime import datetime, timezone, timedelta
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent
JST = timezone(timedelta(hours=9))
data = json.loads((ROOT / '1129ele_2_complete.json').read_text())
rows = data['rows']


def payloads(topic):
    return [(row, json.loads(row['value'])) for row in rows if row['topic'] == topic]


events = payloads('/elevator_safety_events')
states = payloads('/elevator_entry_state')
imu = payloads('/elevator_imu_monitor/state')
transitions = [{**{k: row[k] for k in ('t', 'jst')},
                **{k: p.get(k) for k in ('phase', 'reason')}}
               for row, p in events if p['event'] == 'phase_transition']
stop = next(r['t'] for r in transitions if r['phase'] == 'WAIT_DESTINATION')
fault = next(r['t'] for r in transitions if r['reason'] == 'LIFT_MOVED_AFTER_STOP')
door = []
for row in rows:
    if row['topic'] == '/elevator_door_state':
        raw, *fields = row['value'].split(',')
        door.append((row, dict(raw=raw, **dict(f.split('=', 1) for f in fields))))
first_open = next(row for row, p in door if row['t'] > stop and p['confirmed_open'] == '1')
waiting_door = [p for row, p in door if stop <= row['t'] < fault]
run = Path('/home/koko-chan-nuc/kuwa_ws2/records/runs/run_lrmiy0jr')
manifest = json.loads((run / 'manifest.json').read_text())
source = run.parents[2]
relevant = ('lift_cycle.py', 'lift_cycle_ros.py', 'elevator_door_node.py',
            'door_plane.py', 'arrival_map.py', 'detector.py', 'node.py')
source_checks = {name: hashlib.sha256((source / name).read_bytes()).hexdigest() == digest
                 for name, digest in manifest['source_sha256'].items()
                 if name.startswith('src/') and Path(name).name in relevant}
comparison = {}
for name in ('1129ele', '1129ele_1'):
    other = json.loads((ROOT / (name + '.json')).read_text())
    entries = [json.loads(r['value']) for r in other['rows'] if r['topic'] == '/elevator_entry_state']
    comparison[name] = dict(duration_sec=other['duration_sec'],
                            entry_phases=list(dict.fromkeys(p['phase'] for p in entries)),
                            last_lift_cycle=entries[-1]['lift_cycle'])
summary = dict(
    bag=data['path'], duration_sec=data['duration_sec'],
    end_jst=datetime.fromtimestamp((data['start_ns']/1e9)+data['duration_sec'], JST).isoformat(),
    transitions=transitions,
    first_confirmed_open_after_stop={k: first_open[k] for k in ('t', 'jst')},
    open_confirmation_seconds_after_fault=first_open['t']-fault,
    door_while_waiting=dict(count=len(waiting_door), raw_counts=dict(Counter(p['raw'] for p in waiting_door)),
                            inputs_valid_counts=dict(Counter(p['inputs_valid'] for p in waiting_door)),
                            confirmed_open_counts=dict(Counter(p['confirmed_open'] for p in waiting_door))),
    event_counts=dict(Counter(p['event'] for _, p in events)),
    arrival_door_states=dict(Counter(row['value'].split(',')[0] for row in rows
                                    if row['topic'] == '/elevator_arrival_door_state')),
    final_state={k: states[-1][1][k] for k in ('phase', 'lift_cycle', 'arrival_map_stage',
                                              'arrival_map_ready', 'map_switched')},
    source_matches_run=source_checks, previous_bags=comparison,
    limits='Recorded classifications and controller states; no independent physical floor, door contact or video ground truth. No ROS context, replay, commands or configuration changes.')
(ROOT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
assert all(source_checks.values())
assert summary['door_while_waiting']['raw_counts'] == {'CLOSED': 67}
assert summary['final_state']['phase'] == 'STOP_LATCHED'
assert not summary['final_state']['map_switched']

fig, axes = plt.subplots(3, 1, figsize=(12, 7), sharex=True, constrained_layout=True)
start = 1795927560  # 2026-11-29 13:46:00 JST
def x(row):
    return data['start_ns']/1e9 + row['t'] - start

axes[0].plot([x(r) for r, p in imu if p['vertical_acceleration_mps2'] is not None],
             [p['vertical_acceleration_mps2'] for r, p in imu if p['vertical_acceleration_mps2'] is not None],
             color='#0057b8', marker='.', markersize=3)
for threshold in (-.25, .25):
    axes[0].axhline(threshold, color='gray', linestyle=':', linewidth=1)
axes[0].set_ylabel('Vertical acceleration\n(filtered, m/s²)')
controller = ['WAIT_CLOSE', 'WAIT_LIFT_START', 'WAIT_LIFT_STOP', 'WAIT_DESTINATION', 'STOP_LATCHED']
rr = [(r, p) for r, p in states if p['phase'] in controller]
axes[1].step([x(r) for r, p in rr], [controller.index(p['phase']) for r, p in rr], where='post', color='#7c3c9d')
axes[1].set_yticks(range(len(controller)), controller, fontsize=8)
axes[1].set_ylim(-.5, len(controller)-.5)
axes[1].set_ylabel('Controller')
door_states = ['UNKNOWN', 'BLOCKED', 'CLOSED', 'OPEN']
axes[2].step([x(r) for r, p in door], [door_states.index(p['raw']) for r, p in door], where='post', color='#008060')
axes[2].set_yticks(range(len(door_states)), door_states, fontsize=8)
axes[2].set_ylabel('Door classifier')
axes[2].set_xlabel('Seconds after 13:46:00 JST, 2026-11-29')
for ax in axes:
    ax.set_xlim(40, 105)
    ax.grid(alpha=.2)
    ax.axvline(data['start_ns']/1e9 + fault - start, color='#c02a2a', linestyle='--', linewidth=1)
fig.suptitle('1129ele_2: ascent detected -> destination confirmation wait -> descent -> latched stop\nDoor OPEN confirmed after the fault; no arrival map switch or exit goal')
fig.savefig(ROOT / 'exit_timeline.png', dpi=160)
print('Summary and timeline saved; recorded state assertions passed.')
