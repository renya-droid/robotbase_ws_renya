"""Launch one door detector per bank cabin without a motion controller."""

import sys
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root / 'tools'))
    from configure import profile_dir, profile_paths, validate

    site, config = validate(root, allow_unreviewed=True)
    if site.get('elevator_mode') != 'bank':
        raise ValueError('ドア観測は複数基プロファイル専用です')
    entry = config['elevator_entry_map_diff']['ros__parameters']
    import yaml
    bank_path = Path(entry['elevator_bank_config'])
    if not bank_path.is_absolute():
        bank_path = profile_dir(root) / bank_path
    bank = yaml.safe_load(bank_path.read_text())
    base = config['elevator_door_node']['ros__parameters']
    nodes = []
    for elevator in bank['elevators']:
        params = dict(base)
        for key in ('door_left_x', 'door_left_y', 'door_right_x',
                    'door_right_y', 'elevator_inside_sign'):
            params[key] = elevator['parameters'][key]
        params['door_state_topic'] = elevator['door_topic']
        nodes.append(Node(package='elevator_space_navigation',
                          executable='elevator_door_node',
                          name=f"elevator_door_ev{elevator['id']}",
                          output='screen', parameters=[params]))
    return LaunchDescription(nodes)
