import copy
import pytest
from elevator_space_navigation.sweep_protocol import SweepGate

CTX=dict(owner_id='owner',epoch=3,nav_token=7,nav_uuid='goal',geometry='map',phase='NAV_ACTIVE',goal=[0.,1.,0.])
PATH=('path',100000000000)

def packet(**kw):
    p=dict(schema=1,**{k:CTX[k] for k in ('owner_id','epoch','nav_token','nav_uuid','geometry')},
           selected_goal=CTX['goal'],boot_id='boot',sequence=1,issued_ros=100.,ready=True,state='CLEAR',
           plan_id=PATH[0],plan_stamp_ns=PATH[1],health={'scan':{'valid':True},'pose':{'valid':True}},reasons=[])
    p.update(kw);return p

def ingest(g,p,now=10.,ctx=CTX,path=PATH):return g.ingest(p,ctx,path,now,100.)

def active():
    g=SweepGate();g.begin(8.);return g

def test_near_blockage_requests_stop():
    g=active();assert ingest(g,packet(state='BLOCKED',reasons=['FORWARD_PATH_OBSTACLE'],first_affected_distance_m=.64))=='SWEEP_NEAR_PATH_BLOCKED'

def test_far_blockage_has_bounded_replan_window():
    g=active();assert ingest(g,packet(state='BLOCKED',first_affected_distance_m=1.5)) is None
    assert g.tick(10.,True) is None
    ingest(g,packet(sequence=2,state='BLOCKED',first_affected_distance_m=1.4),now=12.9)
    assert g.tick(13.,True)=='SWEEP_FAR_BLOCKED_PERSISTENT'

def test_clear_current_path_clears_far_timer():
    g=active();ingest(g,packet(state='BLOCKED',first_affected_distance_m=2.))
    ingest(g,packet(sequence=2),now=10.2);assert g.far_since is None;assert g.tick(10.3,True) is None

def test_goal_blockage_is_not_lost_when_route_disappears():
    g=active();p=packet(state='BLOCKED',reasons=['GOAL_BODY_OBSTACLE'],plan_id=None,plan_stamp_ns=None)
    assert ingest(g,p,path=None)=='SWEEP_GOAL_BLOCKED'

@pytest.mark.parametrize('key,value',[('owner_id','previous'),('epoch',2),('nav_token',6),('nav_uuid','old'),('geometry','different')])
def test_other_goal_generation_or_geometry_never_authorizes(key,value):
    g=active();assert ingest(g,packet(**{key:value},state='BLOCKED',reasons=['GOAL_BODY_OBSTACLE'])) is None
    assert g.received is None

def test_old_path_cannot_trigger_near_stop_or_clear_far_state():
    g=active();p=packet(state='BLOCKED',first_affected_distance_m=.1,plan_id='old')
    assert ingest(g,p) is None;assert g.last_decision=='UNAVAILABLE'
    assert g.tick(10.51,True)=='SWEEP_EVALUATION_UNAVAILABLE'

def test_missing_evaluator_heartbeat_requests_stop_after_grace():
    g=SweepGate();g.begin(10.);assert g.tick(11.,True) is None
    assert g.tick(11.6,True)=='SWEEP_EVALUATION_TIMEOUT'

def test_duplicate_packet_does_not_keep_connection_fresh():
    g=active();ingest(g,packet());ingest(g,packet(),now=10.5)
    assert g.received==10.;assert g.tick(10.7,True)=='SWEEP_EVALUATION_TIMEOUT'

def test_stale_evaluation_ignored_even_with_new_sequence():
    g=active();assert ingest(g,packet(issued_ros=99.)) is None;assert g.received is None

def test_evaluator_restart_during_motion_requests_stop():
    g=active();ingest(g,packet());assert ingest(g,packet(boot_id='new',sequence=1))=='SWEEP_MONITOR_RESTARTED'

def test_current_unavailable_is_fail_closed_not_clear():
    g=active();ingest(g,packet(state='INDETERMINATE'))
    assert g.tick(10.3,True) is None;assert g.tick(10.5,True)=='SWEEP_EVALUATION_UNAVAILABLE'

@pytest.mark.parametrize('change',[{'state':'BAD'},{'health':None},{'reasons':[None]},{'sequence':True}])
def test_malformed_packet_cannot_update_heartbeat(change):
    g=active();assert ingest(g,packet(**change)) is None;assert g.received is None

def test_replay_after_stop_epoch_change_never_changes_binding():
    g=active();ingest(g,packet());stopped=dict(CTX,epoch=4,phase='STOPPED')
    assert ingest(g,packet(sequence=200,issued_ros=100.),ctx=stopped) is None
    assert g.sequence==1


def test_repeated_missing_distance_cannot_renew_unavailable_grace():
    g=active()
    for i in range(6):ingest(g,packet(sequence=i+1,state='BLOCKED'),now=10+i*.1)
    assert g.unknown_since==10.
    assert g.tick(10.51,True)=='SWEEP_EVALUATION_UNAVAILABLE'


def test_record_distinguishes_evaluated_unobserved_from_missing_packets():
    g=active()
    p=packet(state='INDETERMINATE',reasons=['SWEEP_TARGET_NOT_OBSERVED_FREE'],calculation_sec=.06)
    ingest(g,p)
    ingest(g,dict(p,sequence=2),now=10.5)
    assert g.tick(10.51,True)=='SWEEP_EVALUATION_UNAVAILABLE'
    assert g.last_evaluation['reasons']==['SWEEP_TARGET_NOT_OBSERVED_FREE']
    assert g.last_evaluation['received_steady']==10.5
    assert g.tick(11.2,True)=='SWEEP_EVALUATION_TIMEOUT'
    # Starting another goal cannot retain the last goal's diagnostic data.
    g.begin(12.)
    assert g.last_evaluation is None
