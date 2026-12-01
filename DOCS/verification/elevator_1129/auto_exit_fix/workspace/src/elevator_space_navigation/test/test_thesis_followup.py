"""Directed occlusion and time-matched motion-distance regression tests."""
import math
from types import SimpleNamespace as NS

import pytest
from elevator_space_navigation.shadow_geometry import directed_shadow
from elevator_space_navigation.motion_distance import MotionDistance
from elevator_space_navigation.trial_record import TrialRecord
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from test_research_comparison import ResearchHarness


@pytest.mark.parametrize('p,expected', [
    ((.9,0),False), ((1.,0),False), ((1.05,0),False), ((1.050001,0),True),
    ((1.3,0),True), ((-1.3,0),False), ((0,1.3),False),
    ((1.6,0),True), ((1.600001,0),False),
    ((1.3,.12),True), ((1.3,-.12),True), ((1.3,.120001),False),
    ((1.05,.1),False), ((1.6,.12),True)])
def test_direction_and_boundaries(p,expected):
    assert directed_shadow(*p,(0.,0.,0.),[dict(hit_range=1.,scan_angle=0.)],.05,.6,.12) == expected


@pytest.mark.parametrize('yaw', [0., .7, math.pi, -2.])
def test_shadow_translation_rotation(yaw):
    ox,oy=5.,-7.;co,si=math.cos(yaw),math.sin(yaw)
    for x,y,expected in [(1.3,.1,True),(-1.3,0.,False),(.8,0.,False),(1.7,0.,False)]:
        assert directed_shadow(ox+co*x-si*y,oy+si*x+co*y,(ox,oy,yaw),
                               [dict(hit_range=1.,scan_angle=0.)],.05,.6,.12)==expected


def test_minimal_real_predicate_reproduces_legacy_and_corrects_comparison():
    node=NS(use_unknown_shadow=True,latest_scan=NS(),robot_x=0.,robot_y=0.,robot_yaw=0.,
            unknown_shadow_width=.12,unknown_start_margin=.05,unknown_shadow_depth=.6,
            normalize_angle=ElevatorEntryMapDiff.normalize_angle.__get__(NS()),comparison_method='legacy')
    check=ElevatorEntryMapDiff.is_in_unknown_shadow.__get__(node)
    shadows=[dict(hit_range=1.,scan_angle=0.)]
    assert check(-1.3,0.,shadows)  # Demonstrates the old antiparallel false positive.
    node.comparison_method='B'
    assert not check(-1.3,0.,shadows)
    assert check(1.3,0.,shadows)
    node.comparison_shadow_geometry='legacy_radial'
    assert check(-1.3,0.,shadows)  # Explicit reproduction switch for archived experiments.


def test_motion_distance_missing_empty_duplicate_and_gap():
    d=MotionDistance()
    d.sample('entry',1.,.4,points=3)
    d.sample('entry',1.2,.3,points=3)
    d.sample('entry',1.2,.1,points=3)
    d.sample('entry',reason='SCAN_STALE')
    d.sample('entry',1.6,.2,points=2)
    d.sample('entry',1.8,None,points=0)
    d.sample('exit',2.,None,points=0)
    a,b=d.summary()['entry'],d.summary()['exit']
    assert a['minimum_m']==.2 and a['distance_samples']==3 and a['valid_scans']==4
    assert a['valid_observation_sec']==pytest.approx(.4)
    assert a['valid_distance_sec']==pytest.approx(.2)
    assert a['duplicate_scans']==1 and a['missing_polls']==1 and a['empty_scans']==1
    assert b['minimum_m'] is None and b['distance_samples']==0


def test_measurements_do_not_replace_judgment_and_are_trial_local():
    r=TrialRecord();r.begin('case','B',{},1.)
    r.decision('ENTRY_ALLOWED',['OK'],1.)
    r.measurement('entry',1.1,stamp=1.,gap=.3,points=1)
    assert r.latest['decision']=='ENTRY_ALLOWED'
    r.result('GOAL_REACHED');row=r.finish(2.)
    import json
    assert json.loads(row['motion_distance_json'])['entry']['minimum_m']==.3
    r.begin('next','B',{},3.)
    assert r.current['motion_distance'].summary()=={}


def test_metric_uses_scan_time_pose_and_missing_adapter(monkeypatch):
    h=ResearchHarness(monkeypatch);h.entry_start_callback(NS(data=True));h.operation_phase='ENTERING'
    h.observation_guard_enabled=True
    h.distance_pub=NS(publish=lambda _:None)
    import numpy as np
    h.get_observation=lambda: dict(evidence=NS(reason='OK',finite=np.array([True]),origin=(0.,0.,0.),
                                                angles=[0.],ranges=[2.]),base_pose=[1.,0.,0.],detail={'scan_stamp':100.})
    h.is_inside_elevator=lambda *p:True;h.is_near_wall_on_static_map=lambda *p:False
    received=[]
    h.distance_from_obstacle_to_footprint=lambda *a:received.append(a) or .4
    h.robot_x=999. # Must never be used to measure this scan's points.
    h.research_distance_sample()
    assert received==[(1.,0.,0.,2.,0.)]
    h.observation_guard_enabled=False;h.research_distance_sample()
    s=h.research_record.current['motion_distance'].summary()['entry']
    assert s['reasons']=={'TIME_SYNC_DISABLED':1} and s['distance_samples']==1


def test_prepared_shadow_is_identical_and_new_frame_does_not_reuse_old_hits():
    from elevator_space_navigation.shadow_geometry import prepare_shadows
    import random
    rng=random.Random(20261108)
    origin=(2.,-3.,.7)
    shadows=[dict(hit_range=rng.uniform(.2,3.),scan_angle=rng.uniform(-math.pi,math.pi)) for _ in range(20)]
    prepared=prepare_shadows(origin,shadows)
    for _ in range(100):
        p=(rng.uniform(-2,6),rng.uniform(-7,1))
        assert directed_shadow(*p,origin,shadows,.05,.6,.12)==directed_shadow(*p,origin,shadows,.05,.6,.12,prepared)


def test_simulated_truth_is_shape_distance_not_sensor_distance():
    import importlib.util
    from pathlib import Path
    path=Path(__file__).resolve().parents[3]/'analysis/thesis_comparison/geometry_truth.py'
    spec=importlib.util.spec_from_file_location('truth',path);truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    assert truth.polygon_gap([(0,0),(1,0),(1,1),(0,1)],[(2,0),(3,0),(3,1),(2,1)])==pytest.approx(1.)
    assert truth.polygon_gap([(0,0),(1,0),(1,1),(0,1)],[(.5,.5),(2,.5),(2,2),(.5,2)])==0.
    assert truth.polygon_gap([(0,0),(1,0),(1,1),(0,1)],[(2,2),(3,2),(3,3),(2,3)])==pytest.approx(math.sqrt(2))


def test_shadow_cell_exclusion_and_area_gate_are_separate_metrics():
    from elevator_space_navigation.comparison import comparison_summary
    def cells(unknown_count):
        return [dict(base_reasons=[],unknown_reasons=['footprint_unknown_shadow'] if i<unknown_count else [],
                     exit_reasons=[],reasons=['footprint_unknown_shadow'] if i<unknown_count else [],
                     type='unknown' if i<unknown_count else 'free') for i in range(4)]
    a=comparison_summary(cells(2),'B')
    assert a['shadow_candidate_exclusions']==2 and a['valid_count']==2
    assert a['shadow_gate_reasons']==[] and a['gate_reasons']==[]
    b=comparison_summary(cells(3),'B')
    assert b['valid_count']==1 and b['shadow_candidate_exclusions']==3
    assert b['shadow_gate_reasons']==['UNKNOWN_AREA_LIMIT']
    assert 'NO_VALID_CANDIDATE' not in b['gate_reasons']
