"""Derive cross-trial evidence and a static timeline from offline extraction."""
from collections import Counter
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent


def main():
    bags = json.loads((ROOT / 'summary.json').read_text())
    details = []
    all_event_counts = Counter()
    for bag in bags:
        records = json.loads((ROOT / bag['records_file']).read_text())
        all_event_counts.update(bag['event_counts'])
        phases = [r for r in bag['events'] if r['value']['event'] == 'phase_transition']
        states = [r for r in records if r['topic'] == '/elevator_entry_state']
        windows = []
        for index, event in enumerate(phases):
            name = event['value']['phase']
            if name not in ('WAIT_CLOSE', 'WAIT_LIFT_START', 'WAIT_LIFT_STOP', 'WAIT_DESTINATION'):
                continue
            start = event['t']
            end = phases[index+1]['t'] if index+1 < len(phases) else bag['duration_sec']
            door_rows = [r for r in records if r['topic'] == '/elevator_door_state'
                         and start <= r['t'] < end]
            doors = [dict(raw=r['value'].split(',')[0],
                          **dict(f.split('=', 1) for f in r['value'].split(',')[1:]))
                     for r in door_rows]
            imu = [r['value'] for r in records if r['topic'] == '/elevator_imu_monitor/state'
                   and start <= r['t'] < end]
            acceleration = [p['vertical_acceleration_mps2'] for p in imu
                            if p.get('vertical_acceleration_mps2') is not None]
            windows.append(dict(phase=name, start_jst=event['jst'], duration_sec=end-start,
                                doors=dict(Counter(p['raw'] for p in doors)),
                                confirmed_closed=sum(p.get('confirmed_closed') == '1' for p in doors),
                                confirmed_open=sum(p.get('confirmed_open') == '1' for p in doors),
                                invalid_inputs=sum(p.get('inputs_valid') == '0' for p in doors),
                                imu_count=len(imu), imu_states=dict(Counter(p['state'] for p in imu)),
                                imu_acceleration_range=[min(acceleration), max(acceleration)] if acceleration else None))
        destination_states = [r for r in states if r['value']['phase'] == 'WAIT_DESTINATION']
        details.append(dict(path=bag['path'], windows=windows,
                            destination_state_count=len(destination_states),
                            destination_confirmed=sum(r['value']['lift_cycle']['confirmed'] for r in destination_states),
                            destination_poststop_open=sum(r['value']['lift_cycle']['exit_door_observed_after_stop']
                                                          for r in destination_states),
                            navigation_goals=sum(r['topic'] == '/elevator_navigation_goal' for r in records),
                            last_phase_event=phases[-1] if phases else None))
    run = Path('/home/koko-chan-nuc/kuwa_ws2/records/runs/run_870w4zf5')
    manifest = json.loads((run / 'manifest.json').read_text())
    checks = {name: hashlib.sha256((run.parents[2] / name).read_bytes()).hexdigest() == digest
              for name, digest in manifest['source_sha256'].items()
              if Path(name).name in ('lift_cycle.py', 'lift_cycle_ros.py', 'motion_watchdog.py',
                                    'door_plane.py', 'elevator_door_node.py', 'detector.py', 'node.py')}
    latest_config = {k: manifest['effective_entry'][k] for k in
                     ('lift_auto_exit_after_stop_open', 'lift_allow_closed_continuation',
                      'lift_require_human_destination', 'arrival_exit_mode')}
    aggregate = dict(bag_count=len(bags), event_counts=dict(all_event_counts), bags=details,
                     latest_manifest=str(run / 'manifest.json'), latest_config=latest_config,
                     source_hash_matches=checks,
                     method='Offline deserialization, no ROS context/DDS, replay or robot commands. '
                            'Rows use recorded receive times; final periodic states can precede shutdown events.')
    (ROOT / 'findings.json').write_text(json.dumps(aggregate, ensure_ascii=False, indent=2)+'\n')
    assert len(bags) == 11
    assert all_event_counts['nav_terminal_result'] == 5
    assert sum(b['navigation_goals'] for b in details) == 5
    assert all_event_counts.get('arrival_map_begin', 0) == 0
    assert all_event_counts.get('automatic_exit_authorized', 0) == 0
    assert all(checks.values())
    assert all(r['value']['result_status'] == 4 and r['value']['error_code'] == 0
               for b in bags for r in b['events'] if r['value']['event'] == 'nav_terminal_result')

    plt.rcParams['font.family'] = 'Noto Sans CJK JP'
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), constrained_layout=True)
    levels = dict(STOP_LATCHED=-1, WAIT_CLOSE=0, WAIT_LIFT_START=1, WAIT_LIFT_STOP=2,
                  WAIT_DESTINATION=3, READY_EXIT=4)
    selected = [next(b for b in bags if Path(b['path']).name == '1129-3'),
                next(b for b in bags if Path(b['path']).name == '1129ele_2'),
                next(b for b in bags if '\\' in Path(b['path']).name)]
    labels = ['1129-3：閉扉確認が成立せず180秒で停止',
              '1129ele_2：停止後、開扉確認前の再移動判定で停止',
              '14:05開始の乗車：開扉後も目的階確認待ち、再閉扉後に終了']
    for ax, bag, label in zip(axes, selected, labels):
        phases = [r for r in bag['events'] if r['value']['event'] == 'phase_transition'
                  and r['value']['phase'] in levels]
        start = next(r['t'] for r in phases if r['value']['phase'] == 'WAIT_CLOSE')
        phases = [r for r in phases if r['t'] >= start]
        ax.step([r['t']-start for r in phases], [levels[r['value']['phase']] for r in phases],
                where='post', color='#23579b', marker='o', markersize=3)
        records = json.loads((ROOT / bag['records_file']).read_text())
        destination = next((r['t'] for r in phases if r['value']['phase'] == 'WAIT_DESTINATION'), None)
        if destination is not None:
            opened = next((r for r in records if r['topic'] == '/elevator_door_state'
                           and r['t'] > destination and 'confirmed_open=1' in r['value']), None)
            if opened:
                ax.axvline(opened['t']-start, color='#248447', linestyle='--', linewidth=1)
                ax.annotate('停止後の開扉確定', (opened['t']-start, 3.65),
                            xytext=(-5 if label.startswith('1129ele_2') else 5, 0),
                            textcoords='offset points',
                            ha='right' if label.startswith('1129ele_2') else 'left',
                            color='#248447', fontsize=9)
        ax.set_yticks(list(levels.values()), ['安全停止', '閉扉待ち', '発進待ち', '停止待ち', '目的階確認待ち', '退出準備'])
        ax.set_ylim(-1.3, 4.4)
        ax.set_title(label, loc='left', fontsize=11)
        ax.set_xlabel('乗車・車体停止確認からの経過秒')
        ax.grid(alpha=.2)
    fig.suptitle('2026-11-29 エレベーター：停止箇所は試行ごとに異なる\n全記録で到着側地図切替・退出指令の開始なし', fontsize=13)
    fig.savefig(ROOT / 'trial_timeline.png', dpi=160)
    print('11 bags checked; 5 entry successes; no arrival-map/automatic-exit events; 7 source hashes match.')


if __name__ == '__main__':
    main()
