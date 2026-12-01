"""Concave cabin outlines and whole-footprint admission; no ROS graph."""
import math
from pathlib import Path

import pytest
import yaml

from elevator_space_navigation.arrival_geometry import (
    cabin_initial_pose, footprint_inside, inside_polygon, load_geometry, transfer_pose, selected_initial_pose,
)

# A neck with a wider cabin, like the Nakanoshima maps.
POLYGON=[(0.,-.5),(2.,-.5),(2.,-1.),(4.,-1.),(4.,1.),(2.,1.),(2.,.5),(0.,.5)]


@pytest.mark.parametrize('reverse',[False,True])
def test_concave_polygon_accepts_neck_and_chamber_but_rejects_recess(reverse):
    polygon=list(reversed(POLYGON)) if reverse else POLYGON
    assert inside_polygon((1.,0.),polygon)
    assert inside_polygon((3.,.8),polygon)
    assert not inside_polygon((1.8,.8),polygon)
    assert not inside_polygon((1.,.49),polygon)
    assert inside_polygon((1.,.47),polygon)


def test_footprint_corners_cannot_bridge_a_concave_wall():
    # All four corners are inside this U, but the upper edge crosses the recess.
    polygon=[(0.,0.),(4.,0.),(4.,4.),(3.,4.),(3.,1.),(1.,1.),(1.,4.),(0.,4.)]
    assert all(inside_polygon(p,polygon) for p in [(3.5,2.),(3.5,.5),(.5,.5),(.5,2.)])
    g=dict(elevator_polygon_x=[p[0] for p in polygon],elevator_polygon_y=[p[1] for p in polygon])
    assert not footprint_inside((2.,1.25,0.),g,(1.5,1.5,.75,.75))


def test_wall_clearance_applies_to_footprint_edges():
    # The tip of a recess approaches an edge while the corners remain well clear.
    polygon=[(0.,0.),(4.,0.),(4.,4.),(2.5,4.),(2.,2.01),(1.5,4.),(0.,4.)]
    g=dict(elevator_polygon_x=[p[0] for p in polygon],elevator_polygon_y=[p[1] for p in polygon])
    assert not footprint_inside((2.,1.25,0.),g,(1.5,1.5,.75,.75))
    assert footprint_inside((2.,1.2,0.),g,(1.5,1.5,.75,.75))


def test_load_concave_outline_and_reject_invalid_vertex_order(tmp_path):
    root=Path(__file__).resolve().parents[3]
    data=yaml.safe_load((root/'config/profiles/nakanoshima/arrival.local.yaml').read_text())
    path=tmp_path/'arrival.yaml';path.write_text(yaml.safe_dump(data))
    assert load_geometry(path)['use_elevator_polygon']
    g=data['arrival_geometry']
    # A crossing polygon with nonzero signed area must also be rejected.
    g['elevator_polygon_x']=[0.,4.,0.,3.]
    g['elevator_polygon_y']=[0.,3.,4.,0.]
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError,match='simple and ordered'):load_geometry(path)
    g['elevator_polygon_x']=[0.,1.,1.,0.]
    g['elevator_polygon_y']=[0.,0.,0.,1.]
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError,match='degenerate'):load_geometry(path)


def test_nakanoshima_map_order_door_direction_and_transferred_footprint():
    root=Path(__file__).resolve().parents[3]
    folder=root/'config/profiles/nakanoshima'
    entry=yaml.safe_load((folder/'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    target=load_geometry(folder/'arrival.local.yaml')
    assert Path(entry['map_yaml_path']).name=='atc4.yaml'
    assert Path(target['map_yaml_path']).name=='atc6.yaml'
    assert entry['switch_map_before_exit'] and not entry['switch_map_after_exit']
    assert entry['door_left_x']==entry['door_right_x']<min(entry['elevator_polygon_x'])+.001
    assert entry['elevator_inside_sign']==target['elevator_inside_sign']==1.
    # East-facing robot in the wide end; handoff retains its pose relative to the door.
    pose=(228.75,13.1,0.)
    dimensions=(.3,.3,.34,.34)
    assert footprint_inside(pose,entry,dimensions)
    transferred=transfer_pose(entry,target,pose)
    assert footprint_inside(transferred,target,dimensions)
    seed=cabin_initial_pose(entry,target,pose)
    assert footprint_inside(seed,target,dimensions)
    assert math.isclose(transferred[2],0.)


def test_concave_arrival_seed_uses_observed_position_when_centroid_clips_neck():
    root=Path(__file__).resolve().parents[3]
    folder=root/'config/profiles/nakanoshima'
    source=yaml.safe_load((folder/'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    target=load_geometry(folder/'arrival.local.yaml')
    pose=(228.8,12.95,math.pi/4)
    dimensions=(.3,.3,.34,.34)
    assert footprint_inside(pose,source,dimensions)
    assert not footprint_inside(cabin_initial_pose(source,target,pose),target,dimensions)
    seed=selected_initial_pose(source,target,pose,dimensions=dimensions)
    assert seed==transfer_pose(source,target,pose)
    assert footprint_inside(seed,target,dimensions)
    # Explicit settings are never silently replaced; the caller checks admission.
    configured=(0.,0.,0.)
    assert selected_initial_pose(source,target,pose,configured,dimensions)==configured
    # If neither automatic candidate fits, keep an invalid result for the caller's stop gate.
    rejected=selected_initial_pose(source,target,(0.,0.,math.pi/4),dimensions=dimensions)
    assert not footprint_inside(rejected,target,dimensions)


def test_valid_centroid_seed_remains_the_default():
    root=Path(__file__).resolve().parents[3]
    folder=root/'config/profiles/nakanoshima'
    source=yaml.safe_load((folder/'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    target=load_geometry(folder/'arrival.local.yaml')
    pose=(228.75,13.1,0.)
    assert selected_initial_pose(source,target,pose,dimensions=(.3,.3,.34,.34))==cabin_initial_pose(source,target,pose)


def test_handoff_checks_transferred_seed_before_loading_map():
    from types import SimpleNamespace as NS
    from elevator_space_navigation.arrival_map import ArrivalMapHandoff
    root=Path(__file__).resolve().parents[3]
    folder=root/'config/profiles/nakanoshima'
    source=yaml.safe_load((folder/'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    node=NS(**source)
    stops=[]
    node.arrival_geometry=load_geometry(folder/'arrival.local.yaml')
    node.robot_x,node.robot_y,node.robot_yaw=228.8,12.95,math.pi/4
    node.lift_times=lambda:(100.,100.)
    node.lift_cycle=NS(can_exit=lambda *_:True)
    node.navigation_unresolved=lambda:False
    node.path_checking=False
    node.inputs_valid=lambda:True
    node.doorway_region=lambda:'INSIDE'
    node.lift_body_stopped=lambda *_:True
    node.lift_foreign_active_ids=set()
    node.exit_map_done_pub=NS(publish=lambda _:None)
    node.safety_event=lambda *args,**kwargs:None
    node.publish_status=lambda _:None
    node.request_motion_stop=stops.append
    ArrivalMapHandoff.begin_arrival_map(node)
    assert node.arrival_map_stage=='LOAD' and not stops
    assert node.arrival_expected_pose==transfer_pose(source,node.arrival_geometry,
        (node.robot_x,node.robot_y,node.robot_yaw))
    node.arrival_initial_pose=[0.,0.,0.]
    node.arrival_map_stage=None
    ArrivalMapHandoff.begin_arrival_map(node)
    assert node.arrival_map_stage is None
    assert stops==['ARRIVAL_INITIAL_POSE_OUTSIDE_CABIN']
