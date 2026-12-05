import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
import yaml
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def optional_sweep_evaluator(context):
    path = LaunchConfiguration('params_file').perform(context)
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    params = config.get('elevator_entry_map_diff', {}).get('ros__parameters', {})
    enabled = params.get('sweep_monitor_enabled', False)
    record = params.get('sweep_monitor_record_only', False)
    if type(enabled) is not bool or type(record) is not bool:
        raise ValueError('sweep monitor switches must be YAML booleans')
    if not enabled and not record:
        return []
    return [Node(package='elevator_space_navigation', executable='elevator_sweep_evaluator',
                 name='elevator_sweep_evaluator', output='screen', parameters=[params])]


def optional_amcl_refresh(context):
    path = LaunchConfiguration('params_file').perform(context)
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    params = config.get('elevator_entry_map_diff', {}).get('ros__parameters', {})
    enabled = params.get('amcl_refresh_enabled', False)
    if type(enabled) is not bool:
        raise ValueError('amcl_refresh_enabled must be a YAML boolean')
    if not enabled:
        return []
    if params.get('pose_topic', '/amcl_pose') != '/amcl_pose' or params.get('use_odom_pose', False):
        raise ValueError('AMCL refresh requires /amcl_pose and use_odom_pose: false')
    return [Node(package='elevator_space_navigation', executable='elevator_amcl_refresh',
                 name='elevator_amcl_refresh', output='screen',
                 parameters=[{'use_sim_time': params.get('use_sim_time', False)}])]


def door_and_entry_nodes(context):
    path = LaunchConfiguration('params_file').perform(context)
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    entry = config.get('elevator_entry_map_diff', {}).get('ros__parameters', {})
    bank_file = LaunchConfiguration('bank_file').perform(context) or entry.get('elevator_bank_config', '')
    nodes = []
    overrides = {'start_immediately': LaunchConfiguration('start_immediately').perform(context) == 'true'}
    if bank_file:
        bank_file = os.path.abspath(os.path.expanduser(bank_file))
        with open(bank_file, encoding='utf-8') as stream:
            bank = yaml.safe_load(stream)
        base = config.get('elevator_door_node', {}).get('ros__parameters', {})
        for elevator in bank['elevators']:
            params = dict(base)
            for key in ('door_left_x','door_left_y','door_right_x','door_right_y','elevator_inside_sign'):
                if key in elevator['parameters']:
                    params[key] = elevator['parameters'][key]
            params['door_state_topic'] = elevator['door_topic']
            nodes.append(Node(package='elevator_space_navigation', executable='elevator_door_node',
                name=f"elevator_door_ev{elevator['id']}", output='screen', parameters=[params]))
        overrides.update(elevator_bank_config=bank_file, auto_start_on_closed=False, start_immediately=False, stop_latching_enabled=True)
    else:
        nodes.append(Node(package='elevator_space_navigation', executable='elevator_door_node',
            name='elevator_door_node', output='screen', parameters=[path]))
    nodes.append(Node(package='elevator_space_navigation', executable='elevator_entry_map_diff',
        name='elevator_entry_map_diff', output='screen', parameters=[path, overrides],
        remappings=[('/elevator_door_state','/elevator_bank/unused')] if bank_file else []))
    return nodes


def generate_launch_description():
    package_share = get_package_share_directory(
        'elevator_space_navigation'
    )
    default_params_file = os.path.join(
        package_share,
        'config',
        'elevator_robotbase.yaml',
    )
    params_file = LaunchConfiguration('params_file')
    start_immediately = LaunchConfiguration('start_immediately')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='DoorNode and EntryNode shared parameters YAML',
        ),
        DeclareLaunchArgument(
            'start_immediately',
            default_value='false',
            description=(
                'Start entry immediately instead of waiting for '
                '/elevator_entry_start'
            ),
        ),
        DeclareLaunchArgument('bank_file', default_value='', description='Optional multi-elevator geometry and door topics'),
        OpaqueFunction(function=door_and_entry_nodes),
        OpaqueFunction(function=optional_sweep_evaluator),
        OpaqueFunction(function=optional_amcl_refresh),
    ])
