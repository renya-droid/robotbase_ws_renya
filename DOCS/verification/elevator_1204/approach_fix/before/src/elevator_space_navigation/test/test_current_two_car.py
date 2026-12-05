"""Two-car field configuration through production selection and passive launch."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys

import pytest
import yaml
from launch import LaunchContext
from std_msgs.msg import String

from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_motion_watchdog import Harness
from test_sweep_launch import launch_module

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'tools'))
from configure import validate


class BankOwner(ElevatorBankLink, Harness):
    pass


@pytest.mark.parametrize('selected', [2, 3])
def test_observed_car_binds_its_geometry_and_shared_onward_route(monkeypatch, selected):
    monkeypatch.setenv('ELEVATOR_PROFILE', 'current_2cars')
    site, cfg = validate()
    params = cfg['elevator_entry_map_diff']['ros__parameters']
    h = BankOwner(monkeypatch)
    h.params.update(params)
    for key, value in params.items(): setattr(h, key, value)
    h.create_subscription = lambda *a, **kw: NS()
    h.setup_elevator_bank()
    assert set(h.bank_selector.elevators) == {2, 3}
    h.bank_stage, h.bank_started = 'WAIT_ARRIVAL', h.now
    h.bank_dynamic_doorway_occupied = lambda: False
    h.configure_door_based_frame = lambda: ElevatorEntryMapDiff.configure_door_based_frame(h)
    h.publish_geometry_markers = lambda: None
    h.waypoint_cycle_armed = True
    h.robot_x, h.robot_y, h.robot_yaw = h.bank_selector.elevators[selected]['approach']
    monkeypatch.setattr('elevator_space_navigation.elevator_bank_ros.time.monotonic', lambda: h.now)
    other = 3 if selected == 2 else 2
    h.bank_door_callback(other, String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    h.bank_door_callback(selected, String(data='OPEN,confirmed_open=1,inputs_valid=1'))
    h.bank_tick()
    assert not h.stop_active
    assert h.bank_selected == selected and h.bank_stage == 'APPROACH'
    assert len(h.nav_client.sent) == 1  # Fake Nav2 only; not a ROS endpoint.
    expected = h.bank_arrivals[selected]
    assert h.exit_map_geometry_file == expected['geometry_file']
    assert h.bank_arrival_waypoint_file == site['arrival_waypoint_file']
    assert h.exit_map_geometry['map_yaml_path'] == params['exit_map_yaml_path']
    assert h.door_left_x == h.bank_selector.elevators[selected]['parameters']['door_left_x']
    # Another car opening after selection must not redirect the live journey.
    h.bank_door_callback(other, String(data='OPEN,confirmed_open=1,inputs_valid=1'))
    h.bank_tick()
    assert h.bank_selected == selected and h.exit_map_geometry_file == expected['geometry_file']


def test_real_two_car_profile_launches_only_its_two_detectors(monkeypatch, tmp_path):
    monkeypatch.setenv('ELEVATOR_PROFILE', 'current_2cars')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'logs'))
    _, cfg = validate()
    params = tmp_path/'effective.yaml'
    params.write_text(yaml.safe_dump(cfg))
    ctx = LaunchContext()
    ctx.launch_configurations.update(params_file=str(params), bank_file='', start_immediately='false')
    launch = launch_module()
    calls = []
    monkeypatch.setattr(launch, 'Node', lambda **kw: calls.append(kw))
    launch.door_and_entry_nodes(ctx)
    assert [c['name'] for c in calls] == ['elevator_door_ev2', 'elevator_door_ev3', 'elevator_entry_map_diff']
    assert [c['parameters'][0]['door_state_topic'] for c in calls[:2]] == [
        '/elevator_bank/door_ev2', '/elevator_bank/door_ev3']
    assert calls[-1]['parameters'][1]['start_immediately'] is False
