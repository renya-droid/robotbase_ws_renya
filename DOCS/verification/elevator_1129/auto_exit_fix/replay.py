"""Compare manual/automatic lift gates on recorded inputs without a ROS context."""
import argparse
import json
from pathlib import Path
import yaml

from elevator_space_navigation.lift_cycle import LiftCycle


HERE = Path(__file__).resolve().parent


def run(source, output):
    recorded = json.loads((HERE.parent/'atc6_exit_latest/previous_0.json').read_text())
    before = yaml.safe_load((HERE/'before/config/profiles/nakanoshima/entry.local.yaml').read_text())
    after = yaml.safe_load((source/'config/profiles/nakanoshima/entry.local.yaml').read_text())
    configs = {name: cfg['elevator_entry_map_diff']['ros__parameters'] for name, cfg in
               (('before', before), ('after', after))}
    gates = {name: LiftCycle(wait_timeout=cfg['lift_wait_timeout_sec'],
                            exit_door_after_stop=cfg['lift_exit_door_after_imu_stop'],
                            auto_exit_after_stop_open=cfg['lift_auto_exit_after_stop_open'],
                            allow_closed_continuation=cfg.get('lift_allow_closed_continuation', False))
             for name, cfg in configs.items()}
    armed = False
    histories = {name: [] for name in gates}
    first_ready = None
    for row in recorded['rows']:
        topic = row['topic']
        now, ros = row['t'], recorded['start_ns']/1e9 + row['t']
        if topic == '/elevator_safety_events':
            event = json.loads(row['value'])
            if event['event'] == 'phase_transition' and event['phase'] == 'WAIT_CLOSE' and not armed:
                for gate in gates.values():
                    gate.arm(now, ros)
                armed = True
        elif armed and topic == '/elevator_imu_monitor/state':
            packet = json.loads(row['value'])
            for gate in gates.values():
                gate.receive(packet, now, ros)
        elif armed and topic == '/elevator_door_state':
            raw, *fields = row['value'].split(',')
            fields = dict(field.split('=', 1) for field in fields)
            valid = fields['inputs_valid'] == '1'
            for gate in gates.values():
                gate.tick(now, ros, closed=valid and raw == 'CLOSED' and fields['confirmed_closed'] == '1',
                          opened=valid and raw == 'OPEN' and fields['confirmed_open'] == '1', door_observed_at=now)
        if armed:
            for name, gate in gates.items():
                state = dict(phase=gate.phase, reason=gate.reason, confirmed=gate.confirmed,
                             opened=gate.exit_door_observed_after_stop)
                if not histories[name] or any(histories[name][-1][key] != value for key, value in state.items()):
                    histories[name].append(dict(t=now, jst=row['jst'], **state))
            if gates['after'].can_exit(now, ros):
                first_ready = dict(t=now, jst=row['jst'])
                break
    result = dict(bag=recorded['path'], first_automatic_authorization=first_ready, history=histories,
                  final={name: gate.snapshot() for name, gate in gates.items()},
                  method='Production LiftCycle with recorded IMU and confirmed door messages, armed at the recorded WAIT_CLOSE transition. Comparison ends at the first automatic authorization. No confirmations or commands are injected. Destination-map load/localization/exit motion are absent from this bag and tested separately with simulated services and observations; this does not claim a completed physical exit.')
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    assert first_ready is not None
    assert gates['before'].phase == 'WAIT_DESTINATION' and not gates['before'].confirmed
    assert gates['after'].phase == 'READY_EXIT' and gates['after'].confirmed
    print('Recorded input comparison passed:', first_ready)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.source, args.output)
