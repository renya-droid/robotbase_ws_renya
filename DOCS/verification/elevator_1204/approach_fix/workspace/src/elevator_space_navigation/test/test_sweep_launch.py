import ast
import importlib.util
from pathlib import Path
import yaml
import pytest
from launch import LaunchContext
from elevator_space_navigation.sweep_geometry import DEFAULTS
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff

ROOT=Path(__file__).resolve().parents[3]

@pytest.fixture(autouse=True)
def isolated_launch_log(monkeypatch,tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR',str(tmp_path/'ros_logs'))

def launch_module():
    p=Path(__file__).resolve().parents[1]/'launch/elevator_nodes.launch.py'
    spec=importlib.util.spec_from_file_location('elevator_optional_launch',p)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module

def test_real_profiles_leave_new_monitor_disabled():
    m=launch_module()
    for p in [ROOT/'config/entry.local.yaml',*sorted((ROOT/'config/profiles').glob('*/entry.local.yaml'))]:
        cfg=yaml.safe_load(p.read_text())['elevator_entry_map_diff']['ros__parameters']
        assert cfg.get('sweep_monitor_enabled',False) is False
        context=LaunchContext();context.launch_configurations['params_file']=str(p)
        assert m.optional_sweep_evaluator(context)==[]

def test_optional_node_receives_the_selected_profile(tmp_path):
    m=launch_module();p=tmp_path/'enabled.yaml'
    p.write_text(yaml.safe_dump({'elevator_entry_map_diff':{'ros__parameters':dict(sweep_monitor_enabled=True,map_yaml_path='/tmp/a.yaml')}}))
    context=LaunchContext();context.launch_configurations['params_file']=str(p)
    assert len(m.optional_sweep_evaluator(context))==1

def test_geometry_defaults_match_actual_entry_declarations():
    import inspect
    tree=ast.parse(inspect.getsource(ElevatorEntryMapDiff))
    original={}
    for x in ast.walk(tree):
        if isinstance(x,ast.Call) and isinstance(x.func,ast.Attribute) and x.func.attr=='declare_parameter' and len(x.args)>1:
            try:original[ast.literal_eval(x.args[0])]=ast.literal_eval(x.args[1])
            except (ValueError,TypeError):pass
    for key,value in DEFAULTS.items():assert original[key]==value

def test_evaluator_has_no_motion_or_cancel_api():
    path=Path(__file__).resolve().parents[1]/'elevator_space_navigation/sweep_evaluator.py'
    tree=ast.parse(path.read_text());attrs={x.attr for x in ast.walk(tree) if isinstance(x,ast.Attribute)}
    assert not attrs.intersection({'send_goal_async','cancel_goal_async','create_client'})
    assert '/cmd_vel' not in path.read_text()
