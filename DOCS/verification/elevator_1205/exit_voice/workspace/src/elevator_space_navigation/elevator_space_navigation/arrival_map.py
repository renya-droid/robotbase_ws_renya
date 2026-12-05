"""Stationary map/initial-pose handoff after IMU stop and OPEN, before exit."""
import math
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from nav2_msgs.srv import LoadMap,SetInitialPose,ClearEntireCostmap
from geometry_msgs.msg import PoseWithCovarianceStamped,PoseStamped
from std_msgs.msg import String,Bool
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile,DurabilityPolicy
from .map_identity import file_identity,grid_identity
from .motion_watchdog import motion_locked
from .arrival_geometry import GEOMETRY_KEYS,load_geometry,selected_initial_pose,footprint_inside,frame


class ArrivalMapHandoff:
    def setup_arrival_map(self):
        defaults=dict(switch_map_before_exit=False,arrival_geometry_file='',
            arrival_door_state_topic='/elevator_arrival_door_state',arrival_map_timeout_sec=30.,
            arrival_pose_settle_sec=2.,arrival_pose_tolerance_m=.30,arrival_yaw_tolerance_rad=.35,
            arrival_exit_mode='auto',arrival_initial_pose=[],arrival_exit_local_pose=[],entry_fixed_local_pose=[],
            arrival_max_xy_std_m=.5,arrival_max_yaw_std_rad=.5)
        for key,value in defaults.items():
            if isinstance(value,list):
                self.declare_parameter(key,value,ParameterDescriptor(dynamic_typing=True))
            else:self.declare_parameter(key,value)
            setattr(self,key,self.get_parameter(key).value)
        self.arrival_map_stage=None;self.arrival_map_ready=False;self.arrival_map_future=None
        self.door_geometry_epoch=0
        self.arrival_wait_reasons=[];self.arrival_map_observation=None
        self.arrival_manual_released=False;self.arrival_preview=None
        if self.arrival_exit_mode not in ('auto','map_only','preview','manual'):
            raise ValueError('arrival_exit_mode must be auto/map_only/preview/manual')
        if type(self.switch_map_before_exit) is not bool:raise ValueError('switch_map_before_exit must be boolean')
        for key in ('arrival_initial_pose','arrival_exit_local_pose','entry_fixed_local_pose'):
            value=getattr(self,key)
            if value and (len(value)!=3 or not all(type(v) in (float,int) and math.isfinite(v) for v in value)):
                raise ValueError(key+' must be [x,y,yaw]')
        if self.arrival_exit_mode!='auto' and not self.switch_map_before_exit:
            raise ValueError('Staged exit requires before-exit map switching')
        if not self.switch_map_before_exit:return
        if self.switch_map_after_exit or not self.lift_cycle_enabled:
            raise ValueError('Before-exit handoff requires lift cycle and excludes after-exit switching')
        if self.use_odom_pose or self.pose_topic!='/amcl_pose':
            raise ValueError('Arrival handoff requires live AMCL localization')
        if not self.lift_exit_door_after_imu_stop:raise ValueError('Arrival handoff requires IMU-before-door gating')
        for key in ['arrival_map_timeout_sec','arrival_pose_settle_sec','arrival_pose_tolerance_m','arrival_yaw_tolerance_rad']:
            if not math.isfinite(getattr(self,key)) or getattr(self,key)<=0:raise ValueError(key)
        self.arrival_geometry=load_geometry(self.arrival_geometry_file)
        self.departure_expected_map_identity=file_identity(self.map_yaml_path)
        self.arrival_expected_map_identity=file_identity(self.arrival_geometry['map_yaml_path'])
        for key in ('arrival_max_xy_std_m','arrival_max_yaw_std_rad'):
            if not math.isfinite(getattr(self,key)) or getattr(self,key)<=0:raise ValueError(key)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.arrival_map_sub=self.create_subscription(OccupancyGrid,'/map',self.arrival_map_callback,qos,callback_group=self.input_group)
        self.arrival_exit_service=self.create_service(Trigger,'/elevator_arrival_exit',self.authorize_arrival_exit,callback_group=self.safety_group)
        self.arrival_preview_pub=self.create_publisher(PoseStamped,'/elevator_exit_preview',qos)
        self.arrival_tf_buffer=Buffer();self.arrival_tf_listener=TransformListener(self.arrival_tf_buffer,self)

    @motion_locked
    def door_state_for_epoch(self,msg,epoch):
        if epoch==getattr(self,'door_geometry_epoch',0):self.door_state_callback(msg)

    def begin_arrival_map(self):
        now,ros=self.lift_times()
        if (not self.lift_cycle.can_exit(now,ros) or self.navigation_unresolved() or self.path_checking
                or not self.inputs_valid() or self.doorway_region()!='INSIDE'
                or not self.lift_body_stopped(now,ros) or self.lift_foreign_active_ids):
            self.publish_status('地図切替待ち：IMU停止・開扉・車体停止・かご内位置を確認中');return
        source={k:getattr(self,k) for k in GEOMETRY_KEYS[:5]}
        dims=(self.robot_front_length,self.robot_rear_length,self.robot_left_width,self.robot_right_width)
        self.arrival_expected_pose=selected_initial_pose(source,self.arrival_geometry,(self.robot_x,self.robot_y,self.robot_yaw),getattr(self,'arrival_initial_pose',[]),dimensions=dims)
        if not footprint_inside(self.arrival_expected_pose,self.arrival_geometry,dims):
            self.request_motion_stop('ARRIVAL_INITIAL_POSE_OUTSIDE_CABIN');return
        self.arrival_map_started=now;self.arrival_map_future=None;self.arrival_map_stage='LOAD'
        self.motion_epoch=getattr(self,'motion_epoch',0)+1
        self.nav_token=getattr(self,'nav_token',0)+1
        self.lift_pending_entry=None;self.entry_path_retry_due=None
        self.current_goal_x=self.current_goal_y=self.manual_goal_yaw=None
        self.arrival_map_observation=None;self.arrival_manual_released=False;self.arrival_preview=None
        self.operation_phase='ARRIVAL_MAP_SWITCH'
        self.exit_map_done_pub.publish(Bool(data=False))
        self.safety_event('arrival_map_begin',target=self.arrival_geometry['map_yaml_path'],initial_pose=self.arrival_expected_pose)
        self.publish_status('開扉・IMU停止確認：到着側の地図へ切替中（走行は待機）')

    @motion_locked
    def arrival_map_callback(self,msg):
        try:
            observed=grid_identity(msg)
        except ValueError as exc:
            observed={'error':str(exc)}
        self.arrival_map_observation=(self.lift_times()[0],observed)
        if getattr(self,'arrival_map_ready',False) and observed!=self.arrival_expected_map_identity:
            self.request_motion_stop('ARRIVAL_MAP_CHANGED_AFTER_READY')

    def departure_map_ready(self):
        if getattr(self, 'switch_map_after_exit', False):
            return self.exit_departure_map_ready()
        if not getattr(self,'switch_map_before_exit',False):return True
        expected=getattr(self,'departure_expected_map_identity',None)
        observation=getattr(self,'arrival_map_observation',None)
        return bool(expected and observation and observation[1]==expected)

    def fail_arrival(self,reason):
        self.arrival_map_ready=False;self.arrival_manual_released=False;self.arrival_preview=None
        self.current_goal_x=self.current_goal_y=self.manual_goal_yaw=None
        self.safety_event('arrival_map_failed',stage=self.arrival_map_stage,
                          reasons=getattr(self,'arrival_wait_reasons',[]),reason=reason)
        self.request_motion_stop(reason)

    def arrival_wait(self,reasons):
        reasons=list(reasons)
        if reasons!=getattr(self,'arrival_wait_reasons',[]):
            self.arrival_wait_reasons=reasons
            self.safety_event('arrival_wait',stage=self.arrival_map_stage,reasons=reasons)
        if reasons:self.publish_status('到着確認待ち：'+' / '.join(reasons))
        return not reasons

    def arrival_pose_ready(self):
        now,ros=self.lift_times();health=self.input_health();reasons=[]
        if not all(v['valid'] for v in health.values()):reasons.append('INPUT_STALE_OR_MISSING')
        stamp=health['pose'].get('stamp_sec')
        if stamp is None or stamp<=self.arrival_pose_request_ros:reasons.append('AMCL_BEFORE_INITIAL_POSE')
        scan_stamp=health.get('scan',{}).get('stamp_sec')
        if scan_stamp is None or scan_stamp<=self.arrival_pose_request_ros:reasons.append('SCAN_BEFORE_INITIAL_POSE')
        if getattr(self,'last_pose_frame',None)!='map':reasons.append('AMCL_FRAME_NOT_MAP')
        covariance=getattr(self,'last_pose_covariance',None)
        if covariance is None or any(not math.isfinite(v) or v<0 for v in covariance):
            reasons.append('AMCL_COVARIANCE_INVALID')
        elif (max(covariance[:2])>self.arrival_max_xy_std_m**2
              or covariance[2]>self.arrival_max_yaw_std_rad**2):reasons.append('AMCL_UNCERTAIN')
        x,y,yaw=self.arrival_expected_pose
        if math.hypot(self.robot_x-x,self.robot_y-y)>self.arrival_pose_tolerance_m:reasons.append('AMCL_POSITION_OUTSIDE_TOLERANCE')
        if abs(math.atan2(math.sin(self.robot_yaw-yaw),math.cos(self.robot_yaw-yaw)))>self.arrival_yaw_tolerance_rad:reasons.append('AMCL_YAW_OUTSIDE_TOLERANCE')
        try:
            tr=self.arrival_tf_buffer.lookup_transform('map',self.motion_base_frame,Time())
            stamp=tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9
            self.arrival_tf_health=dict(stamp_ros=stamp,stamp_age_sec=ros-stamp,
                                       after_initial_pose=stamp>self.arrival_pose_request_ros)
            if not -.1<=ros-stamp<=.5 or stamp<=self.arrival_pose_request_ros:reasons.append('TF_STALE_OR_BEFORE_INITIAL_POSE')
            t=tr.transform.translation;q=tr.transform.rotation
            angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            if (not all(math.isfinite(v) for v in (t.x,t.y,angle))
                    or math.hypot(t.x-self.robot_x,t.y-self.robot_y)>.15
                    or abs(math.atan2(math.sin(angle-self.robot_yaw),math.cos(angle-self.robot_yaw)))>.2):reasons.append('TF_AMCL_DISAGREE')
        except Exception:
            self.arrival_tf_health=dict(state='UNAVAILABLE')
            reasons.append('TF_UNAVAILABLE')
        dims=(self.robot_front_length,self.robot_rear_length,self.robot_left_width,self.robot_right_width)
        if not footprint_inside((self.robot_x,self.robot_y,self.robot_yaw),self.arrival_geometry,dims):reasons.append('FOOTPRINT_OUTSIDE_CABIN')
        if not (self.get_door_state()[1] and self.last_door_state_time is not None
                and self.last_door_state_time>self.arrival_pose_barrier):reasons.append('ARRIVAL_OPEN_NOT_CONFIRMED')
        if any(getattr(self,'last_door_'+key+'_stamp',None) is None
               or getattr(self,'last_door_'+key+'_stamp')<=self.arrival_pose_request_ros for key in ('scan','pose')):
            reasons.append('DOOR_EVIDENCE_BEFORE_INITIAL_POSE')
        if self.doorway_region()!='INSIDE':reasons.append('BODY_NOT_INSIDE')
        if not self.lift_body_stopped(now,ros):reasons.append('BODY_STOP_NOT_CONFIRMED')
        if self.lift_foreign_active_ids:reasons.append('FOREIGN_NAVIGATION_ACTIVE')
        observation=getattr(self,'arrival_map_observation',None)
        if not observation or observation[1]!=self.arrival_expected_map_identity:reasons.append('TARGET_MAP_NOT_CONFIRMED')
        return self.arrival_wait(reasons)

    def arrival_exit_preview(self):
        local=getattr(self,'arrival_exit_local_pose',[])
        cx,cy,angle=frame(self.arrival_geometry)
        lx,ly=local[:2] if local else (self.manual_exit_local_x,self.manual_exit_local_y)
        sign=self.arrival_geometry['elevator_inside_sign']
        x=cx+math.cos(angle)*lx-math.sin(angle)*sign*ly
        y=cy+math.sin(angle)*lx+math.cos(angle)*sign*ly
        yaw=angle+(local[2] if local else -sign*math.pi/2)
        return dict(frame_id='map',x=x,y=y,yaw=yaw,map_yaml=self.map_yaml_path,
                    operation_id=getattr(self.lift_cycle,'operation_id',''),arrival_id=getattr(self.lift_cycle,'arrival_id',''))

    @motion_locked
    def authorize_arrival_exit(self,request,response):
        response.success=False
        if (self.arrival_exit_mode!='manual' or self.operation_phase!='ARRIVAL_HOLD'
                or not self.arrival_map_ready or self.stop_active or getattr(self,'shutdown_requested',False)
                or self.navigation_unresolved() or self.path_checking or self.lift_foreign_active_ids
                or not self.stop_route.verified
                or not self.lift_cycle.can_exit(*self.lift_times()) or not self.arrival_pose_ready()):
            response.message='退出不可：manualモードの到着確認完了・新鮮な観測・車体停止が必要です'
            return response
        self.arrival_manual_released=True;self.operation_phase='WAIT_REOPEN'
        self.safety_event('arrival_exit_released',preview=self.arrival_preview)
        response.success=True;response.message='今回の退出を許可しました。開扉等を再確認して送信します'
        return response

    @motion_locked
    def advance_arrival_map(self):
        if self.stop_active or getattr(self,'shutdown_requested',False):return
        now,ros=self.lift_times()
        if (now-self.arrival_map_started>self.arrival_map_timeout_sec
                or not self.lift_cycle.can_exit(now,ros) or not self.lift_body_stopped(now,ros)
                or self.lift_foreign_active_ids):
            self.fail_arrival('ARRIVAL_MAP_TIMEOUT_OR_STOP_EVIDENCE_LOST');return
        try:self._advance_arrival_map()
        except Exception as exc:self.fail_arrival('ARRIVAL_MAP_FAILED '+str(exc))

    def _advance_arrival_map(self):
        now,ros=self.lift_times();stage=self.arrival_map_stage
        if stage=='LOAD':
            if self.arrival_map_future is None:
                if not self.exit_map_client.service_is_ready():
                    self.arrival_wait(['WAIT_MAP_LOAD_SERVICE']);return
                self.exit_map_requires_restart=True
                self.arrival_load_requested_at=now
                self.safety_event('arrival_map_load_requested',map_yaml=self.arrival_geometry['map_yaml_path'],expected=self.arrival_expected_map_identity)
                self.arrival_map_future=self.exit_map_client.call_async(LoadMap.Request(map_url=self.arrival_geometry['map_yaml_path']));return
            if not self.arrival_map_future.done():return
            reply=self.arrival_map_future.result()
            if reply.result!=LoadMap.Response.RESULT_SUCCESS:raise ValueError('map load rejected '+str(reply.result))
            if grid_identity(reply.map)!=self.arrival_expected_map_identity:raise ValueError('MAP_SERVICE_CONTENT_MISMATCH')
            observation=getattr(self,'arrival_map_observation',None)
            if not observation or observation[0]<self.arrival_load_requested_at or observation[1]!=self.arrival_expected_map_identity:
                self.arrival_wait(['WAIT_TARGET_MAP_PUBLICATION']);return
            self.safety_event('arrival_map_load_verified',map_identity=self.arrival_expected_map_identity)
            self.exit_map_switched=True
            updates={k:self.arrival_geometry[k] for k in GEOMETRY_KEYS}
            updates['map_yaml_path']=self.arrival_geometry['map_yaml_path']
            updates['entry_fixed_local_pose']=[]  # departure-local target must not survive the handoff
            result=self.set_parameters_atomically([Parameter(k,value=v) for k,v in updates.items()])
            if not result.successful:raise ValueError(result.reason)
            for k,v in updates.items():
                if k not in ('elevator_polygon_x','elevator_polygon_y'):setattr(self,k,v)
            self.elevator_polygon=list(zip(self.arrival_geometry['elevator_polygon_x'],self.arrival_geometry['elevator_polygon_y']))
            self.elevator_geometry_valid=True;self.configure_door_based_frame();self.load_map()
            if not self.elevator_geometry_valid:raise ValueError('arrival geometry is invalid')
            self.door_geometry_epoch+=1;epoch=self.door_geometry_epoch
            self.destroy_subscription(self.door_state_sub)
            self.door_state_topic=self.arrival_door_state_topic
            self.door_state_sub=self.create_subscription(String,self.door_state_topic,
                lambda msg,e=epoch:self.door_state_for_epoch(msg,e),10,callback_group=self.input_group)
            self.last_door_state_time=None;self.door_confirmed_open=self.door_confirmed_closed=False;self.door_source_valid=False
            self.last_door_scan_stamp=self.last_door_pose_stamp=None
            self.current_goal_x=self.current_goal_y=self.manual_goal_yaw=None
            self.arrival_wait([])
            self.publish_geometry_markers()
            self.arrival_map_future=None;self.arrival_map_stage='INITIAL_POSE'
        elif stage=='INITIAL_POSE':
            if self.arrival_map_future is None:
                if not self.exit_pose_client.service_is_ready():
                    self.arrival_wait(['WAIT_INITIAL_POSE_SERVICE']);return
                x,y,yaw=self.arrival_expected_pose;p=PoseWithCovarianceStamped();p.header.frame_id='map';p.header.stamp=self.get_clock().now().to_msg()
                p.pose.pose.position.x=x;p.pose.pose.position.y=y;p.pose.pose.orientation.z=math.sin(yaw/2);p.pose.pose.orientation.w=math.cos(yaw/2)
                p.pose.covariance[0]=p.pose.covariance[7]=.25;p.pose.covariance[35]=.0685
                self.arrival_pose_request_ros=ros;self.arrival_pose_barrier=now
                self.safety_event('arrival_initial_pose_requested',frame_id='map',pose=self.arrival_expected_pose)
                self.arrival_map_future=self.exit_pose_client.call_async(SetInitialPose.Request(pose=p));return
            if not self.arrival_map_future.done():return
            self.arrival_map_future.result();self.arrival_map_future=None
            self.safety_event('arrival_initial_pose_response',frame_id='map')
            self.arrival_pose_stable_since=None;self.arrival_map_stage='WAIT_LOCALIZATION'
            self.publish_status('2D初期位置を設定：到着側のAMCL・TF・開扉・車体停止を確認中')
        elif stage=='WAIT_LOCALIZATION':
            if not self.arrival_pose_ready():self.arrival_pose_stable_since=None;return
            if self.arrival_pose_stable_since is None:self.arrival_pose_stable_since=now;return
            if now-self.arrival_pose_stable_since<self.arrival_pose_settle_sec:return
            self.arrival_map_stage='CLEAR_GLOBAL'
        elif stage in ('CLEAR_GLOBAL','CLEAR_LOCAL'):
            client=self.global_costmap_clear_client if stage=='CLEAR_GLOBAL' else self.local_costmap_clear_client
            if self.arrival_map_future is None:
                if client.service_is_ready():
                    self.safety_event('arrival_costmap_clear_requested',stage=stage)
                    self.arrival_map_future=client.call_async(ClearEntireCostmap.Request())
                else:self.arrival_wait(['WAIT_SERVICE_'+stage])
                return
            if not self.arrival_map_future.done():return
            self.arrival_map_future.result();self.arrival_map_future=None
            self.safety_event('arrival_costmap_clear_response',stage=stage)
            self.arrival_map_stage='CLEAR_LOCAL' if stage=='CLEAR_GLOBAL' else 'READY'
        elif stage=='READY':
            if not self.arrival_pose_ready():return
            self.arrival_map_ready=True;self.arrival_map_stage=None
            self.operation_phase='WAIT_REOPEN' if getattr(self,'arrival_exit_mode','auto')=='auto' else 'ARRIVAL_HOLD'
            self.door_reopen_confirmed_at=None;self.door_reopen_wait_start_time=None
            self.exit_localization_reset_at=None;self.exit_costmap_clear_requested_at=None;self.exit_door_hold_sent=False;self.exit_path_retry_due=None
            self.exit_map_done_pub.publish(Bool(data=True))
            self.safety_event('arrival_map_ready',initial_pose=self.arrival_expected_pose,target=self.map_yaml_path)
            if getattr(self,'arrival_exit_mode','auto')!='map_only':
                self.arrival_preview=self.arrival_exit_preview()
                self.safety_event('arrival_exit_preview',preview=self.arrival_preview)
                if getattr(self,'arrival_preview_pub',None):
                    pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=self.get_clock().now().to_msg()
                    pose.pose.position.x=self.arrival_preview['x'];pose.pose.position.y=self.arrival_preview['y']
                    pose.pose.orientation.z=math.sin(self.arrival_preview['yaw']/2);pose.pose.orientation.w=math.cos(self.arrival_preview['yaw']/2)
                    self.arrival_preview_pub.publish(pose)
            self.publish_status('到着地図・自己位置確認完了：'+getattr(self,'arrival_exit_mode','auto')+' / '+self.operation_phase)
