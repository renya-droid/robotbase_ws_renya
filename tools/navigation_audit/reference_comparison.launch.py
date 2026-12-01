"""Run the installed AR launch with only its reference-planner supervisor toggled."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    path = Path(get_package_share_directory('ar_reference_planner')) / 'launch/launcher2_reference_ar.launch.py'
    spec = importlib.util.spec_from_file_location('installed_ar_comparison_source', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    original = module.generate_launch_description()
    entities, count = [], 0
    for entity in original.entities:
        executable = entity.node_executable if isinstance(entity, Node) else ''
        if not isinstance(executable, str):
            executable = ''.join(getattr(part, 'text', '') for part in executable)
        if executable == 'reference_planner_auto_supervisor':
            entity = GroupAction(actions=[entity], condition=IfCondition(
                LaunchConfiguration('reference_planner_enabled')))
            count += 1
        entities.append(entity)
    if count != 1:
        raise RuntimeError('Expected exactly one reference supervisor in installed AR launch')
    return LaunchDescription([
        DeclareLaunchArgument('reference_planner_enabled', default_value='false'), *entities])
