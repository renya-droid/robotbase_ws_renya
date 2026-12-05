"""Disk-only checks for measured arrival mappings before ROS starts."""
from pathlib import Path
import sys
import pytest
import yaml

from elevator_space_navigation.elevator_bank import load_bank_arrivals


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
from configure import validate_bank, validate_departure_route


def fixture(tmp_path):
    image = tmp_path / 'destination.pgm'
    image.write_text('P2\n1 1\n255\n0\n')
    target = tmp_path / 'destination.yaml'
    target.write_text(yaml.safe_dump({'image': image.name, 'resolution': .05,
                                      'origin': [0., 0., 0.]}))
    geometry = yaml.safe_load((ROOT / 'config/arrival_1121.local.yaml').read_text())
    geometry['arrival_geometry']['map_yaml_path'] = str(target)
    (tmp_path / 'arrival.yaml').write_text(yaml.safe_dump(geometry))
    (tmp_path / 'route.yaml').write_text(yaml.safe_dump({'waypoints': [
        {'number': 1, 'x': 1., 'y': 2., 'angle_radians': 0.}]}))
    bank_path = tmp_path / 'bank.yaml'
    cabin = {'id': 1, 'parameters': {'elevator_inside_sign': 1.},
             'arrival_geometry_file': 'arrival.yaml',
             'arrival_waypoint_file': 'route.yaml'}
    return bank_path, target, cabin


def test_relative_arrival_paths_are_verified(tmp_path):
    bank, target, cabin = fixture(tmp_path)
    arrivals = load_bank_arrivals([cabin], bank, target)
    assert arrivals[1]['geometry_file'] == str(tmp_path / 'arrival.yaml')
    assert arrivals[1]['waypoint_file'] == str(tmp_path / 'route.yaml')


@pytest.mark.parametrize('change', ['missing_geometry', 'missing_route', 'mixed',
                                    'fixed_pose', 'wrong_map', 'nonfinite', 'new_task'])
def test_invalid_arrival_mapping_is_rejected(tmp_path, change):
    bank, target, cabin = fixture(tmp_path)
    cabins = [cabin]
    if change == 'missing_geometry':
        cabin['arrival_geometry_file'] = 'missing.yaml'
    elif change == 'missing_route':
        cabin['arrival_waypoint_file'] = 'missing.yaml'
    elif change == 'mixed':
        cabins.append({'id': 2, 'parameters': {}})
    elif change == 'fixed_pose':
        cabin['parameters']['exit_map_initial_pose'] = [0., 0., 0.]
    elif change == 'wrong_map':
        target = tmp_path / 'other.yaml'
    elif change in ('nonfinite', 'new_task'):
        point = {'x': float('nan'), 'y': 2., 'angle_radians': 0.} if change == 'nonfinite' else {
            'x': 1., 'y': 2., 'angle_radians': 0., 'elevator': True}
        (tmp_path / 'route.yaml').write_text(yaml.safe_dump({'waypoints': [point]}))
    with pytest.raises((ValueError, FileNotFoundError)):
        load_bank_arrivals(cabins, bank, target)


def test_bank_preflight_checks_unique_topics_and_full_body_clearance(tmp_path):
    bank_path, target, cabin = fixture(tmp_path)
    cabin.update(door_topic='/lift/1', approach=[0., -1., 0.])
    cabin['parameters'].update(door_left_x=-.5, door_left_y=0.,
        door_right_x=.5, door_right_y=0., elevator_local_x_min=-.5,
        elevator_local_x_max=.5, elevator_local_y_min=.1,
        elevator_local_y_max=2., use_elevator_polygon=True,
        elevator_polygon_x=[-.5,.5,.5,-.5],
        elevator_polygon_y=[0.,0.,2.,2.])
    entry = dict(switch_map_after_exit=True, switch_map_before_exit=False,
                 exit_map_geometry_file='', exit_map_initial_pose=[],
                 exit_map_yaml_path=str(target), elevator_bank_config='bank.yaml',
                 robot_front_length=.3, robot_rear_length=.3,
                 robot_left_width=.34, robot_right_width=.34)
    bank_path.write_text(yaml.safe_dump({'elevators': [cabin]}))
    _, arrivals = validate_bank(entry, tmp_path)
    assert set(arrivals) == {1}
    bank_path.write_text(yaml.safe_dump({'elevators': [cabin], 'wait_timeout_sec': 0.}))
    assert set(validate_bank(entry, tmp_path)[1]) == {1}
    second = dict(cabin, id=2)
    bank_path.write_text(yaml.safe_dump({'elevators': [cabin, second]}))
    with pytest.raises(ValueError, match='topic'):
        validate_bank(entry, tmp_path)
    cabin['approach'] = [0., -.4, 0.]
    bank_path.write_text(yaml.safe_dump({'elevators': [cabin]}))
    with pytest.raises(ValueError, match='30cm'):
        validate_bank(entry, tmp_path)


def test_departure_route_must_match_the_common_wait_point(tmp_path):
    route = tmp_path / '1018_2.yaml'
    route.write_text(yaml.safe_dump({'waypoints': [
        {'number': 1, 'x': 0., 'y': 0., 'angle_radians': 0.},
        {'number': 2, 'x': 1., 'y': 0., 'angle_radians': 0., 'elevator': True}]}))
    site = {'departure_waypoint_file': str(route),
            'departure_wait_waypoint_number': 2, 'arrival_waypoint_file': None}
    assert validate_departure_route(site) == route
    site['departure_wait_waypoint_number'] = 1
    with pytest.raises(ValueError, match='共通待機点'):
        validate_departure_route(site)


def test_common_onward_route_requires_every_verified_cabin_to_match(tmp_path):
    route = tmp_path/'departure.yaml'
    route.write_text(yaml.safe_dump({'waypoints': [
        dict(number=10, x=0., y=0., angle_radians=0., elevator=True)]}))
    site = dict(departure_waypoint_file=str(route), departure_wait_waypoint_number=10,
                arrival_waypoint_file=str(tmp_path/'1121way.yaml'))
    arrivals = {i: dict(waypoint_file=site['arrival_waypoint_file']) for i in (2, 3)}
    assert validate_departure_route(site, arrivals) == route
    with pytest.raises(ValueError, match='全号機'):
        validate_departure_route(site)
    arrivals[3]['waypoint_file'] = str(tmp_path/'different.yaml')
    with pytest.raises(ValueError, match='全号機'):
        validate_departure_route(site, arrivals)
