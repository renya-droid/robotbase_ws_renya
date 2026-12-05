"""Run old/new bank callbacks against 1204_2 door messages using fake Nav2 only."""
import importlib.util
import json
from pathlib import Path
import sys

import pytest
from std_msgs.msg import String
import yaml

ROOT = Path(__file__).resolve().parent
STAGE = ROOT / 'workspace/src/elevator_space_navigation'
sys.path.insert(0, str(STAGE))
sys.path.insert(0, str(STAGE / 'test'))
from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_motion_watchdog import Harness, message


def run(link):
    records = json.loads((ROOT.parent / 'latest_entry/records.json').read_text())
    metadata = yaml.safe_load(Path('/home/koko-chan-nuc/rosbag2_data/1204_2/metadata.yaml').read_text())
    start = metadata['rosbag2_bagfile_information']['starting_time']['nanoseconds_since_epoch'] / 1e9
    manifest = json.loads(Path('/home/koko-chan-nuc/kuwa_ws2/records/runs/run_wwgpconc/manifest.json').read_text())
    beginning = next(r['value']['stamp_ros'] for r in records
                     if r['topic'] == '/elevator_safety_events'
                     and r['value']['event'] == 'phase_transition'
                     and r['value']['phase'] == 'WAIT_ARRIVAL')
    end = beginning + 90.

    class Owner(link, Harness):
        pass

    with pytest.MonkeyPatch.context() as patch:
        h = Owner(patch)
        params = manifest['effective_entry']
        h.params.update(params)
        for key, value in params.items():
            setattr(h, key, value)
        h.create_subscription = lambda *args, **kwargs: None
        h.setup_elevator_bank()
        h.bank_stage, h.bank_started = 'WAIT_ARRIVAL', beginning
        h.bank_dynamic_doorway_occupied = lambda: False
        h.configure_door_based_frame = lambda: ElevatorEntryMapDiff.configure_door_based_frame(h)
        h.publish_geometry_markers = lambda: None
        h.waypoint_cycle_armed = True
        h.robot_x, h.robot_y, h.robot_yaw = 2.35, 8.05, 2.787
        h.entry_enabled = h.operation_finished = False
        events = []
        for r in records:
            if r['topic'] not in ('/elevator_bank/door_ev2', '/elevator_bank/door_ev3'):
                continue
            t = start + r['t']
            if beginning <= t <= end:
                events.append((t, 0, int(r['topic'][-1]), r['value']))
        events += [(beginning + i * .5, 1, None, None) for i in range(181)]
        selected_at = None
        callback_dispatches = 0
        for t, kind, index, text in sorted(events):
            h.now = t
            # The recorded waiting interval had valid scan and pose inputs.
            for tracker in h.input_trackers.values():
                tracker.receive(message(t), t)
            if kind == 0:
                before = len(h.nav_client.sent)
                h.bank_door_callback(index, String(data=text))
                callback_dispatches += len(h.nav_client.sent) - before
            else:
                h.bank_tick()
            if h.bank_selected is not None and selected_at is None:
                selected_at = t
        return dict(selected_id=h.bank_selected, selected_at=selected_at,
                    final_phase=h.operation_phase, navigation_goals=len(h.nav_client.sent),
                    callback_navigation_goals=callback_dispatches, entry_enabled=h.entry_enabled)


def main():
    spec = importlib.util.spec_from_file_location(
        'elevator_space_navigation.bank_ros_before', ROOT / 'before/elevator_space_navigation/elevator_bank_ros.py')
    before = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(before)
    result = dict(before=run(before.ElevatorBankLink), after=run(ElevatorBankLink))
    assert result['before']['selected_id'] is None
    assert result['after']['selected_id'] == 3
    assert result['after']['callback_navigation_goals'] == 0
    assert result['after']['navigation_goals'] == 0
    assert not result['after']['entry_enabled']
    (ROOT / 'bag_replay.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
