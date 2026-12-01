"""Do not equate an unconfirmed margin with a return in front of a target."""
import numpy as np
import pytest
from test_observation import scan,model
from elevator_space_navigation.observation import ScanEvidence,door_evidence

@pytest.mark.parametrize('reach,status',[(.99,-1),(1.,-1),(1.01,0),(1.021,1)])
def test_target_and_margin_are_distinct(reach,status):
    e=ScanEvidence(scan([reach]*361),[0.,0.,0.])
    actual,detail=e.coverage([[1.,0.]],with_details=True)
    assert actual[0]==status
    assert detail['required_margin_m']==.02
    assert detail['margin_unconfirmed'][0]==(1.<reach<1.02)

def test_free_predicate_is_unchanged_for_margin_and_missing_values():
    for reach in [float('nan'),float('inf'),-.1,0.,.99,1.,1.001,1.019,1.02,1.1,11.]:
        e=ScanEvidence(scan([reach]*361),[0.,0.,0.])
        for distance in np.linspace(.1,2.,21):
            expected=np.isfinite(reach) and .02<=reach<=10. and reach>=distance+.02
            assert (e.coverage([[distance,0.]])[0]==1)==expected

def test_door_margin_failure_stays_unknown_not_open():
    # First near-side probe, a static side wall one cm beyond that target.
    m=model();e=ScanEvidence(scan(),[0.,-1.8,0.])
    target=np.array([-.48,-.4]);d=target-e.origin[:2];distance=np.linalg.norm(d)
    angle=np.arctan2(d[1],d[0]);index=int(np.rint((angle-e.scan.angle_min)/e.scan.angle_increment))
    e.scan.ranges[index]=distance+.01;e=ScanEvidence(e.scan,e.origin)
    state,summary,detail=door_evidence(m,e,[0.,-1.8,0.])
    assert state=='UNKNOWN' and detail['reason']=='DOOR_TARGET_MARGIN_NOT_CONFIRMED'
    assert summary['margin_unconfirmed']>0
    assert summary['blocked']==0

def test_real_return_in_front_of_probe_remains_blocked():
    m=model();e=ScanEvidence(scan(),[0.,-1.8,0.])
    target=np.array([-.48,-.4]);d=target-e.origin[:2]
    index=int(np.rint((np.arctan2(d[1],d[0])-e.scan.angle_min)/e.scan.angle_increment))
    e.scan.ranges[index]=np.linalg.norm(d)-.1;e=ScanEvidence(e.scan,e.origin)
    state,_,detail=door_evidence(m,e,[0.,-1.8,0.])
    assert state=='BLOCKED' and detail['reason']=='PASSAGE_OCCLUDED'
