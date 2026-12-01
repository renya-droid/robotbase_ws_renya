"""Geometry and observation failures without a ROS context or robot nodes."""
import math
from types import SimpleNamespace as NS
import numpy as np
from elevator_space_navigation.sweep_core import SweepCore, forward_suffix, interpolate, navfn_orientations

def core():
    return SweepCore(NS(robot_front_length=.25, robot_rear_length=.25,
                        robot_left_width=.25, robot_right_width=.25, safe_distance=.3))

def test_passed_path_obstacle_does_not_invalidate_forward_sweep():
    suffix, projection = forward_suffix([[0,0,0],[2,0,0],[4,0,0]],[2.1,0,0])
    assert projection['progress'] == 2.1
    c=core()
    assert not c.check_sweep(interpolate(suffix),[(.5,0)],[])['obstacle']
    assert c.check_sweep(interpolate(suffix),[(3,0)],[])['obstacle']

def test_turn_sweep_detects_corner_between_endpoint_orientations():
    c=core();c.clearance=.01
    poses=interpolate([[0,0,0],[0,0,math.pi/2]])
    assert not c.check_sweep(poses[[0,-1]],[(.34,.05)],[])['obstacle']
    assert c.check_sweep(poses,[(.34,.05)],[])['obstacle']

def test_loop_and_progress_regression_are_unavailable_associations():
    _,p=forward_suffix([[0,0,0],[2,0,0],[2,.01,math.pi],[0,.01,math.pi]],[1,0,0])
    assert p['ambiguous']
    _,p=forward_suffix([[0,0,0],[4,0,0]],[1,0,0],previous_progress=2.)
    assert p['regression']

def test_context_switch_discards_old_route():
    c=core();c.set_context(dict(goal_id='a',phase='NAV_ACTIVE'))
    c.plan=np.ones((3,3));c.inputs['plan']={};c.progress=2.
    c.set_context(dict(goal_id='b',phase='NAV_ACTIVE'))
    assert c.plan is None and c.progress is None and 'plan' not in c.inputs

def test_input_receipt_stamp_and_future_failures_are_distinct():
    c=core();c.inputs={'scan':dict(msg=None,receipt=10.,stamp=100.)}
    assert c.health(10.,100.)['scan']['valid']
    assert c.health(12.,100.)['scan']['reason']=='STALE_RECEIPT'
    assert c.health(10.,102.)['scan']['reason']=='STALE_STAMP'
    assert c.health(10.,99.)['scan']['reason']=='FUTURE_STAMP'

def test_navfn_heading_uses_chords_and_keeps_terminal_orientation():
    p=np.array([[0.,0.,0.],[0.,1.,0.],[0.,2.,1.2]])
    out=navfn_orientations(p)
    assert np.allclose(out[:-1,2],math.pi/2)
    assert out[-1,2]==1.2
