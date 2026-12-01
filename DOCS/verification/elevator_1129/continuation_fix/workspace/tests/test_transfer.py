import copy
import sys
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from operator_protocol import confirmation
from configure import validate, load_site
import yaml


def state():
    return dict(stamp_ros=10., phase='WAIT_DESTINATION', safety={},
                lift_cycle=dict(phase='WAIT_DESTINATION', packet_state='STOPPED_ESTIMATED',
                                operation_id='ride1', arrival_id='arrival1', leg_id=1))


def test_confirmation_is_correlated():
    packet = confirmation(state(), 10.1, '2F')
    assert packet['operation_id'] == 'ride1'
    assert packet['arrival_id'] == 'arrival1'
    assert packet['source'] == 'human_operator'


@pytest.mark.parametrize('change', [
    {'stamp_ros': 5.}, {'stamp_ros': float('nan')}, {'phase': 'ENTERING'},
    {'shutdown_requested': True}, {'safety': {'stop_latched': True}},
    {'safety': {'cancel_in_progress': True}}, {'lift_cycle': {}},
])
def test_unsafe_confirmation_rejected(change):
    value = state()
    value.update(change)
    with pytest.raises(ValueError):
        confirmation(value, 10.1, '2F')


@pytest.mark.parametrize('change', [dict(leg_id=0), dict(leg_id=True), dict(arrival_id=''),
                                    dict(operation_id=''), dict(packet_state='UP_CRUISING_ESTIMATED')])
def test_bad_cycle_rejected(change):
    value = copy.deepcopy(state())
    value['lift_cycle'].update(change)
    with pytest.raises(ValueError):
        confirmation(value, 10.1, '2F')


def test_unreviewed_config_cannot_start(tmp_path):
    configured_site(tmp_path)
    path = tmp_path/'config/site.yaml'
    site = yaml.safe_load(path.read_text())
    site['measurements_reviewed'] = False
    path.write_text(yaml.safe_dump(site))
    with pytest.raises(ValueError, match='measurements_reviewed'):
        validate(tmp_path)


def test_real_domain_is_explicit():
    assert load_site()['ros_domain_id'] == 54


def configured_site(tmp_path):
    (tmp_path/'config').mkdir()
    for name in ('site.yaml', 'entry.local.yaml', 'imu.local.yaml'):
        (tmp_path/'config'/name).write_bytes((ROOT/'config'/name).read_bytes())
    site = load_site(tmp_path)
    site.update(measurements_reviewed=True, destination_floor='2F')
    (tmp_path/'config/site.yaml').write_text(yaml.safe_dump(site))
    (tmp_path/'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    (tmp_path/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    path = tmp_path/'config/entry.local.yaml'
    cfg = yaml.safe_load(path.read_text())
    e = cfg['elevator_entry_map_diff']['ros__parameters']
    for key, value in list(e.items()):
        if value is None:
            e[key] = -1. if key.endswith('_min') else 1.
    geometry = dict(door_left_x=0., door_left_y=-.6, door_right_x=0., door_right_y=.6, elevator_inside_sign=1.)
    e.update(geometry)
    cfg['elevator_door_node']['ros__parameters'].update(geometry)
    e.update(map_yaml_path=str(tmp_path/'map.yaml'), robot_front_length=.4, manual_exit_local_y=-1.)
    path.write_text(yaml.safe_dump(cfg))
    return path, cfg


def test_valid_measured_config(tmp_path):
    configured_site(tmp_path)
    validate(tmp_path)


@pytest.mark.parametrize('change', [dict(entry_door_check_once="true"), dict(robot_front_length=-1.),
    dict(use_sim_time=True), dict(manual_exit_local_y=0.), dict(lift_cycle_enabled=False),
    dict(door_command_topic='/door_cmd'), dict(cmd_vel_topic='/cmd_vel'), dict(auto_start_on_closed=True),
    dict(robot_left_width=None), dict(robot_right_width=float('nan')), dict(switch_map_after_exit=True,switch_map_before_exit=True)])
def test_invalid_measured_config(tmp_path, change):
    path, cfg = configured_site(tmp_path)
    cfg['elevator_entry_map_diff']['ros__parameters'].update(change)
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises((ValueError, FileNotFoundError)):
        validate(tmp_path)


def test_research_config_without_floor(tmp_path):
    configured_site(tmp_path)
    path = tmp_path/'config/site.yaml'
    site = yaml.safe_load(path.read_text())
    site.pop('destination_floor', None)
    path.write_text(yaml.safe_dump(site))
    validate(tmp_path)
    site['destination_floor'] = ''
    path.write_text(yaml.safe_dump(site))
    validate(tmp_path)


def test_research_confirmation_keeps_arrival_binding():
    packet = confirmation(state(), 10.1)
    assert packet['floor'] == ''
    assert packet['arrival_id'] == 'arrival1'
    assert packet['confirmed'] is True
    with pytest.raises(ValueError):
        confirmation(state(), 12.)
    moving = state()
    moving['lift_cycle']['packet_state'] = 'UP_CRUISING_ESTIMATED'
    with pytest.raises(ValueError):
        confirmation(moving, 10.1)
