import copy
import numpy as np
import pytest
from elevator_space_navigation.sweep_horizon import DEFAULTS,assess_coverage,stopping_distance
from elevator_space_navigation.sweep_protocol import SweepGate
from test_sweep_stop import CTX,PATH,packet

class Evidence:
    def __init__(self,values):self.values=np.asarray(values)
    def coverage(self,points):return self.values

def test_stopping_envelope_includes_latency_braking_and_margin():
    assert stopping_distance(DEFAULTS)==pytest.approx(.43)
    p=dict(DEFAULTS,sweep_horizon_speed_bound=.4)
    assert stopping_distance(p)==pytest.approx(.86)

@pytest.mark.parametrize('key,value', [('sweep_horizon_deceleration',0),('sweep_horizon_latency_sec',float('nan')),('sweep_horizon_speed_bound',-.2)])
def test_invalid_bound_rejected(key,value):
    with pytest.raises(ValueError):stopping_distance(dict(DEFAULTS,**{key:value}))

def test_far_unknown_is_logged_and_never_classified_free():
    c=assess_coverage(Evidence([1,1,-1,0]),np.zeros((4,1,2)),np.array([0,.3,1.,1.02]),.4)
    assert not c['near_bad'] and c['far_bad']
    assert c['occluded']==1 and c['unobserved']==1 and c['free']==2
    assert c['intervals'][0]['start_m']==1.
    assert c['intervals'][0]['end_m']==1.02

def test_near_unknown_and_turn_at_zero_distance_require_stop():
    c=assess_coverage(Evidence([1,0,1]),np.zeros((3,1,2)),np.array([0,0,1.]),.4)
    assert c['near_bad']

def test_default_full_path_coverage_is_retained():
    c=assess_coverage(Evidence([1,0]),np.zeros((2,1,2)),np.array([0,2.]))
    assert c['near_bad'] and not c['far_bad']

def test_scoped_state_requires_bound_current_goal_and_near_observation():
    ctx=dict(CTX,horizon_profile=DEFAULTS)
    c=dict(near_bad=False,far_bad=True,horizon_m=.43)
    g=SweepGate();g.begin(8.)
    p=packet(state='NEAR_CLEAR_FAR_UNOBSERVED',coverage=c)
    assert g.ingest(p,ctx,PATH,10.,100.) is None
    assert g.last_decision=='NEAR_CLEAR_FAR_UNOBSERVED'
    for change in [dict(near_bad=True),dict(horizon_m=.1)]:
        q=copy.deepcopy(p);q['sequence']+=1;q['coverage'].update(change)
        assert g.ingest(q,ctx,PATH,10.1,100.) is None
        assert g.last_decision=='UNAVAILABLE'
        g=SweepGate();g.begin(8.)
    g=SweepGate();g.begin(8.);g.ingest(p,CTX,PATH,10.,100.)
    assert g.last_decision=='UNAVAILABLE'

@pytest.mark.parametrize('near_missing,expected',[(True,'INDETERMINATE'),(False,'BLOCKED')])
def test_distant_blockage_does_not_bypass_near_observation(near_missing,expected):
    from types import SimpleNamespace as NS
    from builtin_interfaces.msg import Time
    from elevator_space_navigation.sweep_core import SweepCore
    def header(frame):return NS(frame_id=frame,stamp=Time(sec=100))
    def pose(x):return NS(position=NS(x=x,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))
    model=NS(robot_front_length=.3,robot_rear_length=.3,robot_left_width=.29,robot_right_width=.29,
             safe_distance=.3,sweep_horizon_profile=DEFAULTS,get_dynamic_obstacles=lambda:([],[]))
    c=SweepCore(model);c.set_context(dict(goal_id='current',nav_uuid='id',phase='NAV_ACTIVE',stamp=99.,goal=[2.,0.,0.]))
    scan=NS(header=header('base_footprint'))
    c.observation=NS(reason='OK',quality={},origin=[0.,0.,0.],scan=scan,
                      coverage=lambda pts:np.where(pts[:,0]<.2,0,1) if near_missing else np.ones(len(pts),int))
    c.receive('scan',scan,10.);c.receive('pose',NS(header=header('map'),pose=NS(pose=pose(0.))),10.)
    path=NS(header=header('map'),poses=[NS(pose=pose(0.)),NS(pose=pose(2.))])
    c.set_plan(path,10.);c.receive('controller_plan',path,10.)
    c.check_sweep=lambda poses,*_:dict(obstacle=len(poses)>1,shadow=False,first_affected_pose=40 if len(poses)>1 else None)
    result=c.evaluate(10.,100.)
    assert result['state']==expected
    if near_missing:assert 'SWEEP_TARGET_NOT_OBSERVED_FREE' in result['reasons']
