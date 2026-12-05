"""Exercise post-entry selection and async admission without ROS/DDS."""
from concurrent.futures import Future
import math
from types import SimpleNamespace as NS

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
import pytest

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.post_entry_update import PostEntryUpdate
from elevator_space_navigation.observation import ScanEvidence
from test_motion_watchdog import Harness, Goal, Nav
from test_lift_body_stop_start import boarding_owner, odom


class Owner(PostEntryUpdate, Harness):
    send_nav_goal = ElevatorEntryMapDiff.send_nav_goal
    sample_robot_footprint = ElevatorEntryMapDiff.sample_robot_footprint
    sampled_axis_values = staticmethod(ElevatorEntryMapDiff.sampled_axis_values)
    distance_from_obstacle_to_footprint = ElevatorEntryMapDiff.distance_from_obstacle_to_footprint

    def __init__(self, monkeypatch):
        super().__init__(monkeypatch)
        self.lift_cycle_enabled = True
        self.setup_post_entry_update()
        self.post_entry_update_enabled = True
        self.shutdown_requested = False
        self.robot_x, self.robot_y, self.robot_yaw = 0., 1., 0.
        self.operation_phase = 'WAIT_BOARD_STOP'
        self.elevator_geometry_valid = True
        self.lift_cycle = NS(active=False)
        self.lift_foreign_active_ids = set()
        self.lift_imu_readiness = NS(ready=lambda *a: True, stamp=self.now)
        self.lift_times = lambda: (self.now,self.now)
        self.lift_body_stopped = lambda *a: True
        self.reset_lift_body_quiet = lambda: None
        self.sweep_admission_ready = lambda: True
        self.costmap_profile_state = 'entry'
        self.costmap_profile_success = True
        self.costmap_profile_request = None
        self.path_client = Nav()
        self.use_elevator_polygon = True
        self.observation_guard_enabled = False
        self.entry_fixed_local_pose = []
        self.footprint_sample_step = .08
        self.is_inside_elevator = lambda x,y: abs(x)<2 and 0<y<3
        self.is_robot_footprint_safe = lambda *a: True
        self.goal_footprint_yaw = lambda: 0.
        self.distance_to_nearest_obstacle = lambda *a: 1.
        self.announce = lambda *a: None
        self.find_best_goal = self.evaluate
        self.post_entry_arrived('entry', 0.,1.)
        self.advance(.6)

    def advance(self, dt):
        self.now += dt
        self.fresh()
        self.last_door_scan_stamp = self.last_door_pose_stamp = self.now
        self.lift_imu_readiness.stamp = self.now
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.angle_min = -math.pi
        scan.angle_increment = math.pi/720
        scan.range_min,scan.range_max = .01,10.
        scan.ranges = [5.]*1441
        self.latest_scan = scan

    def get_dynamic_obstacles(self):
        self.candidate_scan_msg = self.latest_scan
        return [],[]

    def evaluate(self, *args):
        self.candidate_diagnostics = dict(cells=[
            dict(type='free',score=14.,x=.4,y=1.),
            dict(type='unknown',score=20.,x=.5,y=1.),
            dict(type='free',score=30.,x=2.,y=1.),
        ])
        return .4,1.,14.


def path_to(x=.4, y=1.):
    path = Path()
    path.header.frame_id = 'map'
    for px,py in [(0.,1.),(x,y)]:
        p=PoseStamped(); p.pose.position.x,p.pose.position.y=px,py
        p.pose.orientation.w=1.
        path.poses.append(p)
    return path


def planning(h):
    assert h.post_entry_update_tick()
    assert not h.path_client.sent
    h.advance(.6)
    h.post_entry_update_tick()
    assert len(h.path_client.sent)==1 and not h.nav_client.sent
    handle = Goal()
    h.path_client.future.set_result(handle)
    return handle


def result(handle,path=None,status=GoalStatus.STATUS_SUCCEEDED):
    handle.result.set_result(NS(status=status,result=NS(path=path or path_to())))


def test_newly_observed_space_updates_once_after_distinct_scans_and_path(monkeypatch):
    h=Owner(monkeypatch); handle=planning(h); result(handle)
    assert len(h.nav_client.sent)==1
    assert h.nav_client.sent[0].pose.pose.position.x==.4
    assert h.post_entry_driving and not h.post_entry_pending
    assert not h.entry_door_open_committed  # Adjustment retains live door checks.
    assert any(e['event']=='post_entry_update_requested' for e in h.events())
    nav=Goal(); h.nav_client.future.set_result(nav)
    nav.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert h.operation_phase=='WAIT_BOARD_STOP'
    assert not h.post_entry_driving and not h.post_entry_pending
    assert h.post_entry_reason=='UPDATED'
    h.advance(.6)
    assert not h.post_entry_update_tick()
    assert len(h.nav_client.sent)==1


def test_same_scan_cannot_confirm_new_space(monkeypatch):
    h=Owner(monkeypatch); h.post_entry_update_tick()
    old=h.latest_scan
    h.advance(.7); h.latest_scan=old
    h.post_entry_update_tick()
    assert not h.path_client.sent and not h.nav_client.sent


@pytest.mark.parametrize('failure',['imu','door','old_door_stamp','body','outside','foreign','inputs','profile','stop','shutdown'])
def test_admission_loss_while_planning_never_sends_a_drive(monkeypatch,failure):
    h=Owner(monkeypatch); handle=planning(h)
    if failure=='imu':h.lift_imu_readiness.ready=lambda *a:False
    if failure=='door':h.get_door_state=lambda:('BLOCKED',False,False,{})
    if failure=='old_door_stamp':h.last_door_scan_stamp=h.post_entry_arrival_ros-.1
    if failure=='body':h.lift_body_stopped=lambda *a:False
    if failure=='outside':h.doorway_region=lambda:'OUTSIDE'
    if failure=='foreign':h.lift_foreign_active_ids={'other'}
    if failure=='inputs':h.inputs_valid=lambda:False
    if failure=='profile':h.costmap_profile_state='normal'
    if failure=='stop':h.stop_active=True
    if failure=='shutdown':h.shutdown_requested=True
    result(handle)
    assert not h.nav_client.sent


def test_timeout_cannot_be_undone_by_late_planner_result(monkeypatch):
    h=Owner(monkeypatch); handle=planning(h)
    h.advance(4.)
    h.post_entry_update_tick()
    result(handle)
    assert not h.post_entry_pending and not h.nav_client.sent
    assert not h.stop_active


def test_reset_discards_old_planning_generation(monkeypatch):
    h=Owner(monkeypatch); handle=planning(h)
    h.reset_post_entry_update();h.post_entry_arrived('entry',0.,1.)
    result(handle)
    assert not h.nav_client.sent and h.post_entry_pending


def test_stop_epoch_discards_planner_result(monkeypatch):
    h=Owner(monkeypatch); handle=planning(h);h.motion_epoch+=1
    result(handle)
    assert not h.nav_client.sent


def test_stale_goal_acceptance_cancels_planner_without_motion(monkeypatch):
    h=Owner(monkeypatch);h.post_entry_update_tick();h.advance(.6);h.post_entry_update_tick()
    h.advance(4.);h.post_entry_update_tick();handle=Goal()
    h.path_client.future.set_result(handle)
    assert handle.cancel_calls==1 and not h.nav_client.sent


@pytest.mark.parametrize('kind',['empty','aborted','frame','endpoint','outside','unknown','wall','quaternion','nan'])
def test_unusable_path_retains_original_position(monkeypatch,kind):
    h=Owner(monkeypatch);handle=planning(h);path=path_to()
    if kind=='empty':path.poses.clear()
    if kind=='frame':path.header.frame_id='odom'
    if kind=='endpoint':path.poses[-1].pose.position.x=.2
    if kind=='outside':h.is_inside_elevator=lambda x,y:x<.5
    if kind=='unknown':
        scan=h.latest_scan;scan.ranges=[float('nan')]*len(scan.ranges)
    if kind=='wall':h.is_robot_footprint_safe=lambda *a:False
    if kind=='quaternion':path.poses[-1].pose.orientation.w=0.
    if kind=='nan':path.poses[-1].pose.position.x=float('nan')
    result(handle,path,GoalStatus.STATUS_ABORTED if kind=='aborted' else GoalStatus.STATUS_SUCCEEDED)
    assert not h.nav_client.sent and not h.stop_active
    assert not h.post_entry_pending


def test_unknown_and_too_distant_candidates_cannot_replace_goal(monkeypatch):
    h=Owner(monkeypatch)
    def no_safe(*a):
        h.evaluate();h.candidate_diagnostics['cells'][0]['type']='unknown'
        return 2.,1.,30.
    h.find_best_goal=no_safe
    h.post_entry_update_tick()
    assert not h.path_client.sent and not h.post_entry_pending


def test_current_position_kept_when_score_does_not_improve(monkeypatch):
    h=Owner(monkeypatch)
    def no_better(*a):
        h.evaluate();h.candidate_diagnostics['cells'][0]['score']=10.
        return .4,1.,10.
    h.find_best_goal=no_better
    h.post_entry_update_tick()
    assert not h.post_entry_pending and not h.path_client.sent


def test_original_goal_is_not_resent_to_correct_nav2_arrival_tolerance(monkeypatch):
    h=Owner(monkeypatch)
    h.post_entry_previous_goal=(.4,1.)
    h.post_entry_update_tick()
    assert not h.post_entry_pending and not h.path_client.sent


def test_unsafe_previous_goal_can_be_replaced_by_lower_scoring_safe_space(monkeypatch):
    h=Owner(monkeypatch)
    safe=h.is_robot_footprint_safe
    h.is_robot_footprint_safe=lambda x,y,*a:x>.1 and safe(x,y,*a)
    def lower(*a):
        h.evaluate();h.candidate_diagnostics['cells'][0]['score']=5.
        return .4,1.,5.
    h.find_best_goal=lower
    h.post_entry_update_tick()
    assert h.post_entry_candidate[:2]==(.4,1.)


def test_fixed_boarding_pose_is_not_overwritten(monkeypatch):
    h=Owner(monkeypatch);h.entry_fixed_local_pose=[0.,1.,0.]
    h.post_entry_arrived('entry',0.,1.)
    assert not h.post_entry_pending and h.post_entry_reason=='FIXED_POSE'


def test_pre_entry_scan_does_not_count_as_new_observation(monkeypatch):
    h=Owner(monkeypatch);h.latest_scan.header.stamp.sec=0
    h.post_entry_update_tick()
    assert not h.path_client.sent and h.post_entry_pending


def test_optional_adjustment_holds_lift_arming_until_finished():
    h=boarding_owner();h.post_entry_update_pending=lambda:True
    for _ in range(8):h.now+=.1;odom(h)
    assert h.operation_phase=='WAIT_BOARD_STOP' and not h.lift_cycle.active
    h.post_entry_update_pending=lambda:False
    h.now+=.1;odom(h)
    assert h.operation_phase=='WAIT_LIFT_START'


def test_unknown_adjustment_cannot_bypass_normal_navigation_gate(monkeypatch):
    h=Harness(monkeypatch)
    assert not h.submit_navigation(0.,1.,'entry_adjust')
    assert not h.nav_client.sent


def test_imu_loss_still_stops_adjustment_while_driving(monkeypatch):
    h=boarding_owner();h.operation_phase='ENTERING'
    h.lift_imu_readiness.ready=lambda *a:False
    h.lift_tick()
    assert h.stop_active


def test_door_loss_during_adjustment_cancels_and_stops(monkeypatch):
    h=Owner(monkeypatch);handle=planning(h);result(handle)
    nav=Goal();h.nav_client.future.set_result(nav)
    h.get_door_state=lambda:('BLOCKED',False,False,{})
    h.watchdog_tick()
    assert h.stop_active and nav.cancel_calls==1


def test_adjustment_abort_does_not_retreat_outside(monkeypatch):
    h=Owner(monkeypatch);h.on_entry_navigation_failure=lambda status:ElevatorEntryMapDiff.on_entry_navigation_failure(h,status)
    handle=planning(h);result(handle);nav=Goal();h.nav_client.future.set_result(nav)
    nav.result.set_result(NS(status=GoalStatus.STATUS_ABORTED))
    assert h.stop_active and len(h.nav_client.sent)==1
