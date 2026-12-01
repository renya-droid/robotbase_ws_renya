"""Offline audit and marker lifecycle; these tests create no ROS node."""
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml
from visualization_msgs.msg import Marker

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import inspect_boarding as audit
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff as Entry


@pytest.fixture
def model():
    settings = yaml.safe_load((ROOT/'config/entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    return audit.selector(settings)


@pytest.mark.parametrize('label,boxes', [
    ('empty', []), ('left', [(-.55, 1.1, .35, .35)]),
    ('right', [(.55, 1.1, .35, .35)]),
    ('center', [(0., .5, .35, .35)]),
    ('occluded', [(0., .72, .45, .35)]),
])
def test_offline_scenarios_use_production_predicates_without_motion(model, label, boxes):
    result = audit.inspect(model, label, boxes)
    assert len(result['cells']) == result['area_stats']['total_count'] == 280
    assert result['path_status'] == 'NOT_CHECKED_OFFLINE'
    assert result['ray_classification'] == 'diagnostic_only_not_used_by_selector'
    assert result['first_rejection_only']
    if result['selected_goal']:
        x, y = result['selected_goal'][:2]
        selected = next(c for c in result['cells'] if abs(c['x']-x)<1e-6 and abs(c['y']-y)<1e-6)
        assert selected['type'] == 'free'
        assert not model.is_in_unknown_shadow(x,y,model.get_dynamic_obstacles()[1])
        assert all(model.distance_from_obstacle_to_footprint(
            x,y,model.goal_footprint_yaw(),*p) >= model.safe_distance
                   for p in result['obstacles'])
    else:
        assert result['admission_reasons']
    if label == 'occluded':
        assert any(c['type']=='unknown' for c in result['cells'])
        assert any(c['ray_evidence']=='return_before_cell' for c in result['cells'])
    assert not any(c['type']=='unknown' and c['ray_evidence']=='observed_free'
                   for c in result['cells'])


def test_unmeasured_scan_is_not_called_observed_free(model):
    scan = audit.synthetic_scan(model, [])
    scan.ranges = [float('nan')]*len(scan.ranges)
    from elevator_space_navigation.observation import ScanEvidence
    evidence = ScanEvidence(scan, [model.robot_x,model.robot_y,model.robot_yaw],
                            min_valid=0,min_fraction=0.)
    assert (evidence.coverage([[*model.elevator_local_to_world(0.,1.)]],margin=.05)==0).all()
    assert model.get_dynamic_obstacles() == ([], [])
    # Reproduction of a current decision gap: legacy selection still finds a
    # candidate when no beam supports free space. No threshold is changed here.
    assert model.find_best_goal([],[]) is not None


def test_door_adjacent_box_returns_can_be_filtered_as_static_wall(model):
    audit.synthetic_scan(model,[(0.,.35,.35,.35)])
    near, _ = model.get_dynamic_obstacles()
    audit.synthetic_scan(model,[(0.,.50,.35,.35)])
    inside, _ = model.get_dynamic_obstacles()
    assert len(near)==0 and len(inside)==19


def test_inspection_creates_no_ros_node_or_action_client(monkeypatch, model):
    import rclpy
    from rclpy.node import Node
    import elevator_space_navigation.elevator_entry_map_diff as entry_module
    def forbidden(*_args, **_kwargs):
        raise AssertionError('offline inspection attempted ROS communication')
    monkeypatch.setattr(rclpy, 'init', forbidden)
    monkeypatch.setattr(Node, '__init__', forbidden)
    monkeypatch.setattr(entry_module, 'ActionClient', forbidden)
    assert audit.inspect(model,'empty',[])['path_status']=='NOT_CHECKED_OFFLINE'


class Publisher:
    def __init__(self): self.messages=[]
    def publish(self,msg): self.messages.append(msg)


def test_reset_clears_score_evidence_and_diagnostics():
    fake=NS(area_stats={'old':True},sweep_owner_id='trial',motion_epoch=2,
            motion_lock=threading.RLock(),
            marker_pub=Publisher(),evidence_marker_pub=Publisher(),
            candidate_diagnostics_pub=Publisher(),
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=3_000_000_000,to_msg=lambda: NS())))
    Entry.clear_candidate_evaluation(fake,'BOARDING_RETRY')
    assert fake.area_stats is None
    assert fake.marker_pub.messages[-1].markers[0].action == Marker.DELETEALL
    assert fake.evidence_marker_pub.messages[-1].markers[0].action == Marker.DELETEALL
    record=json.loads(fake.candidate_diagnostics_pub.messages[-1].data)
    assert record['valid'] is False and record['cells']==[]
    assert record['invalidation_reason']=='BOARDING_RETRY'


def test_evidence_record_keeps_scan_and_decision_times(model):
    scan=audit.synthetic_scan(model,[(-.55,1.1,.35,.35)])
    obstacles,shadows=model.get_dynamic_obstacles()
    model.evidence_marker_pub=Publisher()
    model.get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000,to_msg=lambda: NS()))
    cells=[dict(x=x,y=y) for x,y in [model.elevator_local_to_world(0.,.8),
                                      model.elevator_local_to_world(.4,1.2)]]
    detail=Entry.publish_candidate_evidence(model,cells,obstacles,shadows,2.)
    assert detail['scan_stamp']==1. and detail['decision_stamp']==2.
    assert detail['used_obstacle_points']
    assert detail['first_rejection_only']
    assert model.evidence_marker_pub.messages[-1].markers[0].action==Marker.DELETEALL
