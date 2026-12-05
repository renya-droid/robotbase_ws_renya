"""Read-only disk configuration/origin checks. Does not initialize ROS."""

import argparse
import json
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import yaml


def validate_mux(config, velocity_topic='/cmd_vel_stop', lock_topic='/elevator_safety_stop'):
    params = config['twist_mux']['ros__parameters']
    if params.get('use_stamped', False):
        raise ValueError('elevator stop requires unstamped Twist')
    topics, locks = params['topics'], params['locks']
    matching = [v for v in topics.values() if v['topic'] == velocity_topic]
    matching_locks = [v for v in locks.values() if v['topic'] == lock_topic]
    if len(matching) != 1 or len(matching_locks) != 1:
        raise ValueError('dedicated elevator velocity input and lock must each exist exactly once')
    stop, lock = matching[0], matching_locks[0]
    if stop['priority'] != 254 or lock['priority'] != 254:
        raise ValueError('elevator velocity/lock priorities must both be 254')
    if stop['timeout'] != 0.5 or lock['timeout'] != 0.0:
        raise ValueError('elevator input timeout must be 0.5; lock must persist with timeout 0')
    manual = [v for v in topics.values() if v['topic'].lstrip('/') == 'cmd_vel_teleop']
    if (len(manual) != 1 or manual[0]['priority'] != 255
            or manual[0]['timeout'] != 0.5):
        raise ValueError('keyboard teleop must have priority 255 and timeout 0.5')
    if any(v['priority'] >= 254 for v in topics.values() if v is not stop and v is not manual[0]):
        raise ValueError('another velocity input competes with the dedicated stop')
    return {'velocity_topic': velocity_topic, 'lock_topic': lock_topic,
            'priority': 254, 'velocity_timeout_sec': 0.5, 'lock_timeout_sec': 0.0,
            'manual_topic': manual[0]['topic'], 'manual_priority': 255}


def inspect_runtime(workspace, params_path, mux_path):
    workspace = Path(workspace).resolve()
    prefix = Path(get_package_prefix('elevator_space_navigation')).resolve()
    expected = workspace / 'install/elevator_space_navigation'
    if prefix != expected.resolve():
        raise ValueError(f'wrong package overlay: {prefix}, expected {expected}')
    source = Path(__file__).resolve().parent
    expected_source = workspace / 'src/elevator_space_navigation/elevator_space_navigation'
    if source != expected_source.resolve():
        raise ValueError(f'wrong Python source: {source}, expected {expected_source}')
    params = yaml.safe_load(Path(params_path).read_text())
    entry = params['elevator_entry_map_diff']['ros__parameters']
    door = params['elevator_door_node']['ros__parameters']
    for key in ('scan_topic', 'pose_topic', 'use_odom_pose', 'door_left_x',
                'door_left_y', 'door_right_x', 'door_right_y'):
        if entry.get(key) != door.get(key):
            raise ValueError('Door/Entry parameter mismatch: ' + key)
    if not entry.get('use_door_open_check', True):
        raise ValueError('current hardware launch requires door monitoring enabled')
    period = entry.get('watchdog_period_sec', 0.1)
    if not 0 < period < 0.5:
        raise ValueError('stop refresh must be faster than mux input timeout (0.5s)')
    latching = entry.get('stop_latching_enabled', True)
    if type(latching) is not bool:
        raise ValueError('stop_latching_enabled must be boolean')
    mux = (validate_mux(yaml.safe_load(Path(mux_path).read_text()),
                        entry.get('cmd_vel_topic', '/cmd_vel_stop'),
                        entry.get('safety_lock_topic', '/elevator_safety_stop'))
           if latching else {'required': False, 'reason': 'DISABLED_NO_LATCH'})
    return {'package_prefix': str(prefix), 'python_source': str(source),
            'params_file': str(Path(params_path).resolve()),
            'mux_file_on_disk': str(Path(mux_path).resolve()), 'stop_route': mux,
            'live_mux_verified': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workspace')
    parser.add_argument('params_file')
    parser.add_argument('mux_file')
    args = parser.parse_args()
    print(json.dumps(inspect_runtime(args.workspace, args.params_file, args.mux_file),
                     ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
