"""Cabin-face calibration without changing aperture or confirmation gates."""

import math
from types import MethodType, SimpleNamespace as NS

import numpy as np
import pytest

from elevator_space_navigation.door_plane import observation_plane
from elevator_space_navigation.elevator_door_node import ElevatorDoorNode
from elevator_space_navigation.observation import ScanEvidence, door_evidence


def model(depth, offset=.21, normal_yaw=math.pi / 2):
    normal = np.array([math.cos(normal_yaw), math.sin(normal_yaw)])
    tangent = np.array([normal[1], -normal[0]])
    center = np.array([3., 4.])
    m = NS(door_center_x=center[0], door_center_y=center[1],
           door_axis_x=tangent[0], door_axis_y=tangent[1],
           inside_axis_x=normal[0], inside_axis_y=normal[1],
           door_width=.8, door_detection_x_margin=.12,
           door_closed_band=.15, door_open_depth=.4,
           door_min_observation_beams=5, door_open_ratio=.6,
           door_closed_ratio=.25, door_inside_plane_offset_m=offset,
           robot_x=(center + depth * normal)[0],
           robot_y=(center + depth * normal)[1], robot_yaw=0.,
           observation_guard_enabled=False)
    m.world_to_elevator_local = lambda x, y: (
        float((np.array([x, y]) - center) @ tangent),
        float((np.array([x, y]) - center) @ normal))
    m.classify_door_state = MethodType(ElevatorDoorNode.classify_door_state, m)
    return m


def scene(m, closed_depth=None):
    angles = np.linspace(-math.pi, math.pi, 1441)
    ranges = np.full(len(angles), 5.)
    if closed_depth is not None:
        ray = np.column_stack((np.cos(angles), np.sin(angles)))
        n = np.array([m.inside_axis_x, m.inside_axis_y])
        tangent = np.array([m.door_axis_x, m.door_axis_y])
        local = m.world_to_elevator_local(m.robot_x, m.robot_y)
        dot = ray @ n
        distance = np.divide(closed_depth-local[1], dot,
                             out=np.full(len(angles), np.inf),
                             where=np.abs(dot) > 1e-8)
        width = local[0] + distance * (ray @ tangent)
        hit = (distance > .02) & (distance < 5.) & (np.abs(width) < .4)
        ranges[hit] = distance[hit]
    m.latest_scan = NS(ranges=ranges, angle_min=-math.pi,
                       angle_increment=2*math.pi/1440,
                       range_min=.02, range_max=10.)
    return m.latest_scan


@pytest.mark.parametrize('yaw', [0., math.pi/2, -2.1])
def test_inside_closed_face_is_detected_with_original_narrow_band(yaw):
    m = model(1.5, normal_yaw=yaw)
    scene(m, .21)
    assert m.classify_door_state()[0] == 'CLOSED'
    m.door_inside_plane_offset_m = 0.
    assert m.classify_door_state()[0] == 'BLOCKED'


@pytest.mark.parametrize('depth,face', [(-1.5, 0.), (1.5, .21)])
def test_both_observation_paths_recognize_closed_and_open(depth, face):
    m = model(depth)
    for closed, expected in [(face, 'CLOSED'), (None, 'OPEN')]:
        s = scene(m, closed)
        assert m.classify_door_state()[0] == expected
        evidence = ScanEvidence(s, [m.robot_x, m.robot_y, 0.])
        state, _, detail = door_evidence(m, evidence, [m.robot_x, m.robot_y, 0.])
        assert state == expected
        assert detail['door_plane_offset_m'] == (0. if depth < 0 else .21)


@pytest.mark.parametrize('depth', [0., .1, .21, .25])
def test_between_door_faces_is_indeterminate(depth):
    m = model(depth)
    s = scene(m)
    assert m.classify_door_state()[0] == 'UNKNOWN'
    state, _, _ = door_evidence(m, ScanEvidence(s, [m.robot_x, m.robot_y, 0.]),
                                [m.robot_x, m.robot_y, 0.])
    assert state == 'UNKNOWN'


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -.01, True, '0.21'])
def test_invalid_calibration_is_rejected(value):
    with pytest.raises(ValueError, match='finite and nonnegative'):
        observation_plane(model(1.5, value), [3., 5.5])


def test_defaults_preserve_other_profiles_and_geometry():
    m = model(1.5, 0.)
    del m.door_inside_plane_offset_m
    scene(m, 0.)
    assert m.classify_door_state()[0] == 'CLOSED'
    original = (m.door_center_x, m.door_center_y, m.door_width)
    m.door_inside_plane_offset_m = .21
    observation_plane(m, [m.robot_x, m.robot_y])
    assert original == (m.door_center_x, m.door_center_y, m.door_width)


@pytest.mark.parametrize('depth', [-1.5, 1.5])
def test_missing_returns_never_confirm_open(depth):
    m = model(depth)
    s = scene(m)
    s.ranges[:] = float('nan')
    assert m.classify_door_state()[0] == 'UNKNOWN'


def test_arrival_calibration_is_explicit_and_independent(tmp_path):
    import importlib.util
    from pathlib import Path
    import yaml

    root = Path(__file__).resolve().parents[3]
    spec = importlib.util.spec_from_file_location('door_fix_configure', root/'tools/configure.py')
    configure = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(configure)
    geometry = tmp_path/'arrival.yaml'
    geometry.write_text(yaml.safe_dump({'arrival_geometry': dict(
        door_left_x=10., door_left_y=1., door_right_x=10., door_right_y=0.,
        elevator_inside_sign=1.)}))
    cfg = {'elevator_entry_map_diff': {'ros__parameters': dict(
        arrival_geometry_file=str(geometry), arrival_door_state_topic='/arrival')},
        'elevator_door_node': {'ros__parameters': {'door_inside_plane_offset_m': .21}}}
    assert configure.arrival_door_parameters(cfg).get('door_inside_plane_offset_m', 0.) == 0.
    cfg['elevator_door_arrival'] = {'ros__parameters': {'door_inside_plane_offset_m': .1}}
    assert configure.arrival_door_parameters(cfg)['door_inside_plane_offset_m'] == .1
