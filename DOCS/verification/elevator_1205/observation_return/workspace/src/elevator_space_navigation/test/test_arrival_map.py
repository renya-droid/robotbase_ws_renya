"""Map handoff services and admission gates, with no ROS graph or robot motion."""
from concurrent.futures import Future
from types import SimpleNamespace as NS
import math
import threading
from pathlib import Path
from types import MethodType

import pytest
import yaml
from builtin_interfaces.msg import Time as Stamp
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid
from elevator_space_navigation.map_identity import grid_identity
from elevator_space_navigation.arrival_geometry import cabin_initial_pose,footprint_inside,load_geometry,transfer_pose
from elevator_space_navigation.arrival_map import ArrivalMapHandoff
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink

ROOT=Path(__file__).resolve().parents[3]

def geometry():
    return load_geometry(ROOT/'config/arrival.local.yaml')

def sample_map():
    msg=OccupancyGrid();msg.header.frame_id='map';msg.info.width=msg.info.height=2
    msg.info.resolution=.05;msg.data=[0,100,-1,0]
    return msg

class Client:
    def __init__(self):self.requests=[];self.futures=[]
    def service_is_ready(self):return True
    def call_async(self,request):
        self.requests.append(request);f=Future();self.futures.append(f);return f

class Handoff(ArrivalMapHandoff):
    def __init__(self):
        self.motion_lock=threading.RLock();self.stop_active=False;self.stops=[];self.now=100.
        self.arrival_map_started=100.;self.arrival_map_timeout_sec=30.;self.lift_times=lambda:(self.now,self.now)
        self.lift_cycle=NS(can_exit=lambda *_:True,start_after_body_stop=False);self.lift_body_stopped=lambda *_:True
        self.lift_foreign_active_ids=set();self.arrival_map_stage='LOAD';self.arrival_map_future=None
        self.arrival_map_ready=False;self.arrival_geometry=geometry();self.arrival_expected_pose=(44.96,7.96,1.18)
        self.arrival_expected_map_identity=grid_identity(sample_map())
        self.arrival_map_observation=(self.now,self.arrival_expected_map_identity)
        self.arrival_max_xy_std_m=.5;self.arrival_max_yaw_std_rad=.5
        self.last_pose_frame='map';self.last_pose_covariance=(.01,.01,.01)
        self.manual_exit_local_x=0.;self.manual_exit_local_y=-1.2
        self.arrival_preview=None;self.arrival_manual_released=False
        self.stop_route=NS(verified=True)
        self.exit_map_client=Client();self.exit_pose_client=Client()
        self.global_costmap_clear_client=Client();self.local_costmap_clear_client=Client()
        self.exit_map_done_pub=NS(publish=lambda _:None);self.door_geometry_epoch=0
        self.door_state_sub=None;self.input_group=None;self.arrival_door_state_topic='/arrival'
        self.get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Stamp(sec=100)))
        self.set_parameters_atomically=lambda _:NS(successful=True)
        self.configure_door_based_frame=lambda:None;self.load_map=lambda:None
        self.destroy_subscription=lambda _:None;self.create_subscription=lambda *a,**k:NS(callback=a[2])
        self.publish_geometry_markers=lambda:None;self.publish_status=lambda _:None
        self.safety_event=lambda *a,**k:None;self.arrival_pose_settle_sec=2.
        self.ready=True;self.arrival_pose_ready=lambda:self.ready
    def request_motion_stop(self,reason):self.stops.append(reason);self.stop_active=True

def finish(h,client,result=None):
    h.advance_arrival_map()
    if isinstance(result,LoadMap.Response) and result.result==0:
        result.map=sample_map();h.arrival_map_callback(result.map)
    client.futures[-1].set_result(result);h.advance_arrival_map()

def test_stationary_service_sequence_waits_for_localization_and_both_clears():
    h=Handoff();finish(h,h.exit_map_client,LoadMap.Response(result=0))
    assert h.arrival_map_stage=='INITIAL_POSE' and h.exit_map_switched
    assert h.door_state_topic=='/arrival' and h.door_geometry_epoch==1
    finish(h,h.exit_pose_client)
    assert h.arrival_map_stage=='WAIT_LOCALIZATION' and not h.arrival_map_ready
    p=h.exit_pose_client.requests[0].pose
    assert p.header.frame_id=='map' and p.pose.pose.position.x==44.96
    h.ready=False;h.now=103.;h.advance_arrival_map();assert h.arrival_pose_stable_since is None
    h.ready=True;h.advance_arrival_map();h.now=104.;h.advance_arrival_map()
    assert h.arrival_map_stage=='WAIT_LOCALIZATION'
    h.now=105.;h.advance_arrival_map();assert h.arrival_map_stage=='CLEAR_GLOBAL'
    finish(h,h.global_costmap_clear_client);assert not h.arrival_map_ready
    finish(h,h.local_costmap_clear_client);assert not h.arrival_map_ready
    h.ready=False;h.advance_arrival_map();assert h.arrival_map_stage=='READY' and not h.arrival_map_ready
    h.ready=True;h.advance_arrival_map()
    assert h.arrival_map_ready and h.arrival_map_stage is None and not h.stops

@pytest.mark.parametrize('failure',['timeout','imu','motion','foreign'])
def test_lost_stationary_evidence_stops_without_sending_services(failure):
    h=Handoff()
    if failure=='timeout':h.now=131.
    if failure=='imu':h.lift_cycle=NS(can_exit=lambda *_:False)
    if failure=='motion':h.lift_body_stopped=lambda *_:False
    if failure=='foreign':h.lift_foreign_active_ids={'another-goal'}
    h.advance_arrival_map()
    assert h.stop_active and not h.arrival_map_ready and not h.exit_map_client.requests

def test_map_failure_never_sets_initial_pose_or_allows_exit():
    h=Handoff();finish(h,h.exit_map_client,LoadMap.Response(result=255))
    assert h.stop_active and not h.exit_pose_client.requests and not h.arrival_map_ready

def test_old_door_callbacks_cannot_reauthorize_target_geometry():
    h=Handoff();received=[];h.door_state_callback=received.append
    h.door_geometry_epoch=1;h.door_state_for_epoch('old',0);h.door_state_for_epoch('new',1)
    assert received==['new']

def test_measured_cabin_center_seed_fits_successful_boarding_heading():
    g=geometry();source=dict(door_left_x=.717526245117,door_left_y=9.917693328857,
        door_right_x=1.066542434692,door_right_y=11.005068969727,elevator_inside_sign=1.)
    pose=(-.19339208621864692,11.144956733330627,2.5546788942903236)
    # Old and target map polygons differ; blindly moving the old position is invalid.
    assert not footprint_inside(transfer_pose(source,g,pose),g,(.3,.3,.29,.29))
    seed=cabin_initial_pose(source,g,pose)
    assert footprint_inside(seed,g,(.3,.3,.29,.29))
    assert seed[2]==pytest.approx(1.1863812828547007)
    assert not footprint_inside((seed[0],seed[1]+2.,seed[2]),g,(.3,.3,.29,.29))

def test_live_pose_gate_requires_fresh_pose_tf_open_and_whole_footprint():
    h=Handoff();del h.arrival_pose_ready
    h.arrival_pose_request_ros=99.;h.arrival_pose_barrier=99.;h.last_door_state_time=100.
    h.last_door_scan_stamp=h.last_door_pose_stamp=100.
    h.arrival_pose_tolerance_m=.3;h.arrival_yaw_tolerance_rad=.35
    h.robot_x,h.robot_y,h.robot_yaw=h.arrival_expected_pose
    h.robot_front_length=h.robot_rear_length=.3;h.robot_left_width=h.robot_right_width=.29
    h.motion_base_frame='base_link';h.doorway_region=lambda:'INSIDE';h.get_door_state=lambda:('',True,False,False)
    health={'pose':dict(valid=True,stamp_sec=100.),'scan':dict(valid=True,stamp_sec=100.)};h.input_health=lambda:health
    tr=NS(header=NS(stamp=Stamp(sec=100)),transform=NS(translation=NS(x=h.robot_x,y=h.robot_y),rotation=NS(w=math.cos(h.robot_yaw/2),z=math.sin(h.robot_yaw/2),x=0.,y=0.)))
    h.arrival_tf_buffer=NS(lookup_transform=lambda *_:tr)
    assert h.arrival_pose_ready()
    health['pose']['stamp_sec']=98.;assert not h.arrival_pose_ready()
    health['pose']['stamp_sec']=100.;tr.header.stamp.sec=98;assert not h.arrival_pose_ready()
    tr.header.stamp.sec=100;h.last_door_state_time=98.;assert not h.arrival_pose_ready()
    h.last_door_state_time=100.;h.get_door_state=lambda:('',False,True,False);assert not h.arrival_pose_ready()
    h.get_door_state=lambda:('',True,False,False)
    h.last_pose_covariance=(1.,.01,.01);assert not h.arrival_pose_ready()
    assert 'AMCL_UNCERTAIN' in h.arrival_wait_reasons
    h.last_pose_covariance=(.01,.01,.01);h.last_pose_frame='odom';assert not h.arrival_pose_ready()
    h.last_pose_frame='map';health['scan']['stamp_sec']=98.;assert not h.arrival_pose_ready()
    health['scan']['stamp_sec']=100.;h.arrival_map_observation=None;assert not h.arrival_pose_ready()
    h.arrival_map_observation=(100.,h.arrival_expected_map_identity)
    h.last_door_pose_stamp=98.;assert not h.arrival_pose_ready()
    assert 'DOOR_EVIDENCE_BEFORE_INITIAL_POSE' in h.arrival_wait_reasons


@pytest.mark.parametrize('blocker', [None, 'pose', 'tf', 'door'])
def test_optional_before_exit_handoff_reaches_goal_only_with_live_evidence(blocker):
    """Run production transitions with fake services; never initialize a ROS node.

    IMU/body-stop authorization is supplied by the harness. AMCL/TF/door data
    and the Nav2 send boundary are simulated, not measurements from hardware.
    """
    h=Handoff()
    cfg=yaml.safe_load((ROOT/'config/entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    for k,v in cfg.items():setattr(h,k,v)
    h.switch_map_before_exit=True;h.switch_map_after_exit=False
    assert h.switch_map_before_exit and not h.switch_map_after_exit
    assert h.lift_auto_exit_after_stop_open and h.lift_exit_door_after_imu_stop
    h.arrival_geometry=load_geometry(h.arrival_geometry_file)
    h.robot_x,h.robot_y,h.robot_yaw=(-.19339208621864692,11.144956733330627,2.5546788942903236)
    h.navigation_unresolved=lambda:False;h.path_checking=False;h.inputs_valid=lambda:True
    h.doorway_region=lambda:'INSIDE';h.arrival_map_stage=None
    h.get_logger=lambda:NS(info=lambda _:None,warn=lambda _:None,error=lambda _:None)
    for name in ('configure_door_based_frame','world_to_elevator_local','elevator_local_to_world',
                 'wait_for_door_reopen_and_exit','prepare_navigation_after_elevator_move','force_exit_elevator'):
        setattr(h,name,MethodType(getattr(ElevatorEntryMapDiff,name),h))
    h.lift_exit_allowed=MethodType(LiftCycleLink.lift_exit_allowed,h)
    h.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(h.now*1e9),to_msg=lambda:Stamp(sec=int(h.now))))
    sent=[];h.send_nav_goal=lambda x,y,mode:sent.append((x,y,mode)) or True
    h.set_inflation_radius=lambda:None
    h.hold_door_open_during_exit=cfg.get('hold_door_open_during_exit',False)
    h.use_exit_path_precheck=cfg.get('use_exit_path_precheck',False)
    h.door_reopen_settle_sec=cfg.get('door_reopen_settle_sec',3.)
    h.begin_arrival_map()
    assert h.arrival_map_stage=='LOAD' and not sent
    finish(h,h.exit_map_client,LoadMap.Response(result=0))
    assert h.exit_map_client.requests[0].map_url==h.arrival_geometry['map_yaml_path']
    finish(h,h.exit_pose_client)
    h.robot_x,h.robot_y,h.robot_yaw=h.arrival_expected_pose
    assert footprint_inside(h.arrival_expected_pose,h.arrival_geometry,
                            (h.robot_front_length,h.robot_rear_length,h.robot_left_width,h.robot_right_width))
    del h.arrival_pose_ready
    h.now=101.
    h.last_door_state_time=h.now
    h.last_door_scan_stamp=h.last_door_pose_stamp=h.now
    health={'pose':dict(valid=True,stamp_sec=h.now),'scan':dict(valid=True,stamp_sec=h.now)}
    h.input_health=lambda:health
    tr=NS(header=NS(stamp=Stamp(sec=101)),transform=NS(
        translation=NS(x=h.robot_x,y=h.robot_y),rotation=NS(
            w=math.cos(h.robot_yaw/2),z=math.sin(h.robot_yaw/2),x=0.,y=0.)))
    h.arrival_tf_buffer=NS(lookup_transform=lambda *_:tr)
    h.get_door_state=lambda:('OPEN',blocker!='door',False,{'open':4})
    if blocker=='pose':health['pose']['stamp_sec']=h.arrival_pose_request_ros
    if blocker=='tf':tr.header.stamp.sec=99
    h.advance_arrival_map()
    assert not sent and not h.arrival_map_ready
    h.now=103.;h.last_door_state_time=h.now
    if blocker!='pose':health['pose']['stamp_sec']=h.now
    if blocker!='tf':tr.header.stamp.sec=103
    h.advance_arrival_map()
    if blocker:
        assert h.arrival_map_stage=='WAIT_LOCALIZATION' and not h.arrival_map_ready
        h.now=131.;h.advance_arrival_map()
        assert h.stop_active and not sent
        return
    assert h.arrival_map_stage=='CLEAR_GLOBAL'
    finish(h,h.global_costmap_clear_client);finish(h,h.local_costmap_clear_client)
    h.advance_arrival_map()
    assert h.arrival_map_ready and h.operation_phase=='WAIT_REOPEN' and not sent
    h.wait_for_door_reopen_and_exit()
    assert not sent
    h.now+=h.door_reopen_settle_sec
    health['pose']['stamp_sec']=health['scan']['stamp_sec']=h.now
    tr.header.stamp.sec=int(h.now)
    h.last_door_state_time=h.last_door_scan_stamp=h.last_door_pose_stamp=h.now
    h.wait_for_door_reopen_and_exit()
    assert len(sent)==1 and sent[0][2]=='force_exit'
    door=h.arrival_geometry
    dx=door['door_right_x']-door['door_left_x']
    dy=door['door_right_y']-door['door_left_y']
    width=math.hypot(dx,dy)
    ux,uy=dx/width,dy/width
    sign=door['elevator_inside_sign']
    cx=(door['door_left_x']+door['door_right_x'])/2
    cy=(door['door_left_y']+door['door_right_y'])/2
    expected=(cx+h.manual_exit_local_x*ux-h.manual_exit_local_y*uy*sign,
              cy+h.manual_exit_local_x*uy+h.manual_exit_local_y*ux*sign)
    assert sent[0][:2]==pytest.approx(expected,abs=.0001)
    assert h.operation_phase=='EXITING' and h.goal_sent and not h.stops
    h.force_exit_elevator()
    assert len(sent)==1  # a second main-loop/manual invocation cannot duplicate it


@pytest.mark.parametrize('mode',['map_only','preview','manual'])
def test_staged_modes_do_not_exit_until_explicit_manual_release(mode):
    h=Handoff();h.arrival_exit_mode=mode;h.arrival_map_stage='READY'
    h.switch_map_before_exit=True;h.lift_cycle_enabled=True;h.map_yaml_path=h.arrival_geometry['map_yaml_path']
    h.navigation_unresolved=lambda:False;h.path_checking=False
    h.advance_arrival_map()
    assert h.operation_phase=='ARRIVAL_HOLD' and h.arrival_map_ready
    assert not LiftCycleLink.lift_exit_allowed(h)
    reply=h.authorize_arrival_exit(None,NS(success=False,message=''))
    assert reply.success is (mode=='manual')
    if mode=='manual':
        assert h.operation_phase=='WAIT_REOPEN' and LiftCycleLink.lift_exit_allowed(h)
        assert not h.authorize_arrival_exit(None,NS(success=False,message='')).success
    else:assert h.operation_phase=='ARRIVAL_HOLD'
    assert (h.arrival_preview is not None) is (mode!='map_only')


def test_map_service_success_needs_matching_new_publication():
    h=Handoff();h.arrival_map_observation=None
    h.advance_arrival_map();h.exit_map_client.futures[-1].set_result(LoadMap.Response(result=0,map=sample_map()))
    h.advance_arrival_map()
    assert h.arrival_map_stage=='LOAD' and not h.exit_pose_client.requests
    assert h.arrival_wait_reasons==['WAIT_TARGET_MAP_PUBLICATION']
    h.arrival_map_observation=(h.now-1,h.arrival_expected_map_identity);h.advance_arrival_map()
    assert h.arrival_map_stage=='LOAD'
    h.arrival_map_callback(sample_map());h.advance_arrival_map()
    assert h.arrival_map_stage=='INITIAL_POSE'


def test_wrong_map_response_and_later_map_change_stop():
    h=Handoff();h.advance_arrival_map()
    wrong=sample_map();wrong.data=[0,0,0,0]
    h.exit_map_client.futures[-1].set_result(LoadMap.Response(result=0,map=wrong));h.advance_arrival_map()
    assert h.stop_active and not h.exit_pose_client.requests and h.current_goal_x is None
    h=Handoff();h.arrival_map_ready=True;h.arrival_map_callback(wrong)
    assert h.stop_active


def test_manual_release_cannot_bypass_lost_evidence():
    h=Handoff();h.arrival_exit_mode='manual';h.arrival_map_stage='READY'
    h.map_yaml_path=h.arrival_geometry['map_yaml_path'];h.navigation_unresolved=lambda:False;h.path_checking=False
    h.advance_arrival_map();h.ready=False
    assert not h.authorize_arrival_exit(None,NS(success=False,message='')).success
    h.ready=True;h.stop_route.verified=False
    assert not h.authorize_arrival_exit(None,NS(success=False,message='')).success
