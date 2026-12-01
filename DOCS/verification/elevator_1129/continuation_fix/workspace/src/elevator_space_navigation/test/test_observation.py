"""Evidence and time/frame failures without ROS contexts."""
import math
from collections import deque
from types import SimpleNamespace as NS
import numpy as np
import pytest
from builtin_interfaces.msg import Time
from elevator_space_navigation.observation import ScanEvidence,door_evidence
from elevator_space_navigation.observation_ros import ObservationGuard

def scan(values=None):
    return NS(ranges=[5.]*361 if values is None else values,angle_min=-math.pi,
        angle_increment=2*math.pi/360,range_min=.02,range_max=10.,time_increment=0.,
        header=NS(frame_id='laser',stamp=Time(sec=100,nanosec=0)))
def model():
    return NS(door_width=1.2,door_detection_x_margin=.12,door_center_x=0.,door_center_y=0.,
        door_axis_x=1.,door_axis_y=0.,inside_axis_x=0.,inside_axis_y=1.,
        door_open_depth=.4,door_closed_band=.15,door_closed_ratio=.25,
        world_to_elevator_local=lambda x,y:(x,y))

@pytest.mark.parametrize('values,reason',[
    ([float('nan')]*361,'SCAN_ALL_NAN'),
    ([2.]*20+[float('nan')]*341,'SCAN_VALID_COUNT_LOW'),
    ([2.]*280+[float('nan')]*81,'SCAN_VALID_FRACTION_LOW'),
    ([float('inf')]*361,'SCAN_VALID_COUNT_LOW'),
    ([float('-inf')]*361,'SCAN_VALID_COUNT_LOW'),
    ([11.]*361,'SCAN_VALID_COUNT_LOW')])
def test_invalid_scan_is_never_free(values,reason):
    e=ScanEvidence(scan(values),[0.,-1.,0.])
    assert e.reason==reason
    assert door_evidence(model(),e,[0.,-1.,0.])[0]!='OPEN'

def test_positive_inf_requires_explicit_generator_contract():
    e=ScanEvidence(scan([float('inf')]*361),[0.,-1.,0.],inf_is_free=True)
    assert e.reason=='OK' and e.coverage([[0.,0.]])[0]==1

def test_missing_target_beams_do_not_become_free_from_other_beams():
    s=scan();s.ranges[260:281]=[float('nan')]*21
    e=ScanEvidence(s,[0.,-1.,0.])
    assert e.reason=='OK'
    assert e.coverage([[0.,0.]])[0]==0
    state,_,_=door_evidence(model(),e,[0.,-1.,0.])
    assert state=='UNKNOWN'

def test_base_on_door_plane_is_not_automatically_unknown_or_open():
    e=ScanEvidence(scan(),[0.,0.,0.])
    state,_,detail=door_evidence(model(),e,[0.,0.,0.])
    assert state=='OPEN'
    assert detail['reason']=='APERTURE_AND_BOTH_SIDES_OBSERVED_FREE'
    e=ScanEvidence(scan([float('nan')]*361),[0.,0.,0.])
    assert door_evidence(model(),e,[0.,0.,0.])[0]=='UNKNOWN'

def test_self_occluded_directions_cannot_prove_open():
    e=ScanEvidence(scan(),[0.,-1.,0.],self_sectors=[1.3,1.8])
    assert e.coverage([[0.,0.]])[0]==0
    assert door_evidence(model(),e,[0.,-1.,0.])[0]=='UNKNOWN'

def test_visible_obstacle_is_not_called_open():
    s=scan();s.ranges[260:281]=[.7]*21
    state,_,detail=door_evidence(model(),ScanEvidence(s,[0.,-1.,0.]),[0.,-1.,0.])
    assert state in ('BLOCKED','CLOSED') and detail['reason']!='APERTURE_AND_BOTH_SIDES_OBSERVED_FREE'

def test_sweep_core_does_not_call_no_obstacle_points_clear_on_all_nan():
    from elevator_space_navigation.sweep_core import SweepCore
    c=SweepCore(NS(robot_front_length=.3,robot_rear_length=.3,robot_left_width=.29,robot_right_width=.29,safe_distance=.3))
    c.set_context(dict(goal_id='current',nav_uuid='id',phase='NAV_ACTIVE',stamp=99.,goal=[0.,1.,0.]))
    s=scan([float('nan')]*361);s.header.frame_id='base_footprint'
    p=NS(header=NS(frame_id='map',stamp=Time(sec=100)),pose=NS(pose=NS(position=NS(x=0.,y=-1.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    c.receive('scan',s,10.);c.receive('pose',p,10.)
    result=c.evaluate(10.,100.)
    assert result['state']=='INDETERMINATE' and result['reasons']==['SCAN_ALL_NAN']

class Guard(ObservationGuard):
    observation_max_scan_age_sec=.25
    observation_pose_gap_sec=.15
    observation_tf_age_sec=.1
    observation_position_tolerance=.15
    observation_yaw_tolerance=.15
    observation_base_frame='base'
    observation_sensor_calibration=[.12,.04,.72,.18]
    observation_inf_is_free=False
    observation_min_valid_beams=30
    observation_min_valid_fraction=.8
    observation_self_occlusion_sectors=[]
    def get_clock(self):return NS(now=lambda:NS(nanoseconds=int(self.ros*1e9)))

def tf(x=0.,y=0.,yaw=0.,z=0.,at=100.):
    return NS(header=NS(stamp=NS(sec=int(at),nanosec=int((at-int(at))*1e9))),
        transform=NS(translation=NS(x=x,y=y,z=z),rotation=NS(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))))

def guard(monkeypatch):
    monkeypatch.setattr('elevator_space_navigation.observation_ros.time.monotonic',lambda:10.)
    g=Guard();g.ros=100.05
    p=NS(header=NS(frame_id='map'),pose=NS(pose=NS(position=NS(x=1.,y=2.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    g.observation_poses=deque([(99.95,p,9.9),(100.05,p,10.)])
    g.observation_tf=NS(lookup_transform=lambda target,source,at:tf(1.,2.) if target=='map' else tf(.12,.04,.18,.72,0.))
    return g

def test_sensor_origin_uses_extrinsic_not_base_reference(monkeypatch):
    snap=guard(monkeypatch).observation_at(scan(),10.)
    assert np.allclose(snap['base_pose'],[1.,2.,0.])
    assert np.allclose(snap['evidence'].origin,[1.12,2.04,.18])

@pytest.mark.parametrize('change,reason',[
    ('old_scan','SCAN_STALE'),('pose_gap','POSE_TIME_GAP'),
    ('wrong_frame','POSE_FRAME_NOT_MAP'),('tf_bias','POSE_TF_INCONSISTENT'),
    ('old_tf','TF_STALE'),('extrinsic','SENSOR_CALIBRATION_MISMATCH'),
    ('tf_missing','TF_PENDING')])
def test_invalid_time_or_frame_is_indeterminate(monkeypatch,change,reason):
    g=guard(monkeypatch)
    if change=='old_scan':g.ros=101.
    if change=='pose_gap':g.observation_poses[0]=(99.,g.observation_poses[0][1],9.)
    if change=='wrong_frame':g.observation_poses[0][1].header.frame_id='odom'
    if change=='tf_bias':g.observation_tf.lookup_transform=lambda *args:tf(1.55,2.)
    if change=='old_tf':g.observation_tf.lookup_transform=lambda *args:tf(1.,2.,at=99.)
    if change=='extrinsic':g.observation_sensor_calibration=[0.,0.,.72,0.]
    if change=='tf_missing':
        def missing(*args):raise RuntimeError('no transform')
        g.observation_tf.lookup_transform=missing
    with pytest.raises(ValueError,match=reason):g.observation_at(scan(),10.)
