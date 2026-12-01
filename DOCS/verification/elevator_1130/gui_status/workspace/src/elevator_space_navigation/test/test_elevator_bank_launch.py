from launch import LaunchContext
import pytest
import yaml
from test_sweep_launch import launch_module


@pytest.mark.parametrize('count', [2, 5])
def test_bank_launch_starts_all_detectors_and_one_passive_entry(monkeypatch,tmp_path,count):
    monkeypatch.setenv('ROS_LOG_DIR',str(tmp_path/'logs'))
    base=tmp_path/'base.yaml';base.write_text(yaml.safe_dump({'elevator_door_node':{'ros__parameters':{'scan_topic':'/real_scan'}},'elevator_entry_map_diff':{'ros__parameters':{}}}))
    bank=tmp_path/'bank.yaml';bank.write_text(yaml.safe_dump({'elevators':[{'id':i,'door_topic':f'/bank/ev{i}','parameters':{'door_left_x':float(i)}} for i in range(1,count+1)]}))
    context=LaunchContext();context.launch_configurations.update(params_file=str(base),bank_file=str(bank),start_immediately='true')
    m=launch_module();calls=[];monkeypatch.setattr(m,'Node',lambda **kw:calls.append(kw))
    m.door_and_entry_nodes(context)
    assert len(calls)==count+1
    assert [c['parameters'][0]['door_state_topic'] for c in calls[:-1]]==[f'/bank/ev{i}' for i in range(1,count+1)]
    assert all(c['parameters'][0]['scan_topic']=='/real_scan' for c in calls[:-1])
    overrides=calls[-1]['parameters'][1]
    assert overrides['elevator_bank_config']==str(bank)
    assert overrides['start_immediately'] is False and overrides['auto_start_on_closed'] is False
    assert overrides['stop_latching_enabled'] is True


def test_fixed_launch_retains_original_profile(monkeypatch,tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR',str(tmp_path/'logs'))
    base=tmp_path/'base.yaml';base.write_text('{}')
    context=LaunchContext();context.launch_configurations.update(params_file=str(base),bank_file='',start_immediately='false')
    m=launch_module();calls=[];monkeypatch.setattr(m,'Node',lambda **kw:calls.append(kw))
    m.door_and_entry_nodes(context)
    assert len(calls)==2 and calls[0]['parameters']==[str(base)]
    assert calls[1]['parameters'][1]=={'start_immediately':False}
