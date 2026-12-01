from pathlib import Path
import json
import tempfile
import yaml
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    import sys
    sys.path.insert(0, str(root / 'tools'))
    from configure import validate, profile_paths, snapshot,arrival_door_parameters
    site, cfg = validate(root)
    paths=profile_paths(root)
    run_root=root/'records/runs';run_root.mkdir(parents=True,exist_ok=True)
    run=Path(tempfile.mkdtemp(prefix='run_',dir=run_root))
    manifest=run/'manifest.json'
    entry=cfg['elevator_entry_map_diff']['ros__parameters']
    bank_file=entry.get('elevator_bank_config', '')
    entry['run_manifest_path']=str(manifest)
    entry['lift_require_human_destination']=site.get('require_human_destination',False) or entry.get('lift_require_human_destination',False)
    run_data=snapshot(root)
    run_data['effective_entry']=dict(entry)
    if entry.get('switch_map_before_exit',False):run_data['effective_arrival_door']=arrival_door_parameters(cfg)
    manifest.write_text(json.dumps(run_data,ensure_ascii=False,indent=2))
    params=str(run/'entry.effective.yaml')
    Path(params).write_text(yaml.safe_dump(cfg,allow_unicode=True))
    imu = yaml.safe_load(paths['imu.local.yaml'].read_text())
    entry_launch = Path(get_package_share_directory('elevator_space_navigation')) / 'launch/elevator_nodes.launch.py'
    nodes = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(entry_launch)),
            launch_arguments={'params_file': params, 'start_immediately': 'false', 'bank_file': bank_file}.items()),
    ]
    if entry.get('lift_cycle_enabled', False):
        nodes.append(Node(package='elevator_imu_monitor', executable='monitor', name='elevator_imu_monitor',
            output='screen', parameters=[imu['elevator_imu_monitor']['ros__parameters'], {'use_sim_time': False}]))
    entry = cfg['elevator_entry_map_diff']['ros__parameters']
    if entry.get('switch_map_before_exit', False):
        door=arrival_door_parameters(cfg)
        nodes.append(Node(package='elevator_space_navigation', executable='elevator_door_node',
            name='elevator_door_arrival', output='screen', parameters=[door]))
    return LaunchDescription(nodes)
