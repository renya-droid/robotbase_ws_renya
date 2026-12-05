"""Time-bound observation adapter shared by Entry, Door and sweep evaluator."""
from collections import deque
import json
import math
import time
import numpy as np
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from std_msgs.msg import String
from .observation import ScanEvidence,pose_vector,angle_delta

class ObservationGuard:
    def setup_observation_guard(self):
        defaults=dict(observation_guard_enabled=False,observation_inf_is_free=False,
            observation_min_valid_beams=30,observation_min_valid_fraction=.8,
            observation_max_scan_age_sec=.25,observation_pose_gap_sec=.15,
            observation_tf_age_sec=.10,observation_position_tolerance=.15,
            observation_yaw_tolerance=.15,observation_base_frame='base_footprint',
            observation_sensor_calibration=[],observation_self_occlusion_sectors=[])
        for k,v in defaults.items():
            # Empty double arrays must have a declared element type in ROS.
            if isinstance(v,list):
                from rcl_interfaces.msg import ParameterDescriptor
                self.declare_parameter(k,v,ParameterDescriptor(dynamic_typing=True))
            else:self.declare_parameter(k,v)
            value=self.get_parameter(k).value
            setattr(self,k,[] if value is None else value)
        for key in defaults:
            value=getattr(self,key)
            if isinstance(value,(int,float)) and not isinstance(value,bool):
                if not math.isfinite(value) or value<=0:raise ValueError(key+' must be positive and finite')
        if self.observation_min_valid_fraction>1:raise ValueError('observation_min_valid_fraction exceeds one')
        self.observation_profile={k:getattr(self,k) for k in defaults} if self.observation_guard_enabled else None
        self.observation_poses=deque(maxlen=160);self.observation_scans=deque(maxlen=20)
        self.observation_last=None
        if self.observation_guard_enabled:
            self.observation_tf=Buffer();self.observation_listener=TransformListener(self.observation_tf,self)
            self.observation_pub=self.create_publisher(String,'/elevator_observation_diagnostics',20)

    def observe_pose(self,msg):
        if self.observation_guard_enabled:
            at=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            self.observation_poses.append((at,msg,time.monotonic()))

    def observe_scan(self,msg):
        if self.observation_guard_enabled:self.observation_scans.append((msg,time.monotonic()))

    def observation_at(self,msg,receipt):
        now_ros=self.get_clock().now().nanoseconds/1e9
        at=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if at<=0:raise ValueError('SCAN_INVALID_STAMP')
        if now_ros-at>self.observation_max_scan_age_sec or time.monotonic()-receipt>self.observation_max_scan_age_sec:
            raise ValueError('SCAN_STALE')
        if at-now_ros>.1:raise ValueError('SCAN_FUTURE')
        if not msg.header.frame_id:raise ValueError('SCAN_FRAME_EMPTY')
        if msg.time_increment*(len(msg.ranges)-1)>.1:raise ValueError('SCAN_DURATION_UNSUPPORTED')
        poses=list(self.observation_poses)
        if not poses:raise ValueError('POSE_MISSING')
        before=[p for p in poses if p[0]<=at+1e-7]
        after=[p for p in poses if p[0]>=at-1e-7]
        if not before or not after:raise ValueError('POSE_BRACKET_PENDING')
        lo,hi=before[-1],after[0]
        if at-lo[0]>self.observation_pose_gap_sec or hi[0]-at>self.observation_pose_gap_sec:
            raise ValueError('POSE_TIME_GAP')
        if lo[1].header.frame_id!='map' or hi[1].header.frame_id!='map':raise ValueError('POSE_FRAME_NOT_MAP')
        a,b=pose_vector(lo[1]),pose_vector(hi[1])
        f=0. if hi[0]==lo[0] else (at-lo[0])/(hi[0]-lo[0])
        pose=a+(b-a)*f;pose[2]=a[2]+angle_delta(b[2],a[2])*f
        stamp=Time.from_msg(msg.header.stamp)
        try:
            base=self.observation_tf.lookup_transform('map',self.observation_base_frame,stamp)
            laser=self.observation_tf.lookup_transform(self.observation_base_frame,msg.header.frame_id,stamp)
        except Exception as exc:raise ValueError('TF_PENDING '+type(exc).__name__)
        def planar(tr,static_allowed):
            q,p=tr.transform.rotation,tr.transform.translation
            values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
            if not np.isfinite(values).all() or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>1e-3:
                raise ValueError('TF_NONFINITE_OR_INVALID')
            if abs(q.x)>.01 or abs(q.y)>.01:raise ValueError('TF_NONPLANAR')
            ta=tr.header.stamp.sec+tr.header.stamp.nanosec/1e9
            if (ta==0 and not static_allowed) or (ta!=0 and abs(ta-at)>self.observation_tf_age_sec):
                raise ValueError('TF_STALE')
            return np.array([p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
        tf_pose=planar(base,False);extrinsic=planar(laser,True)
        delta=float(np.linalg.norm(tf_pose[:2]-pose[:2]));rotation=abs(angle_delta(tf_pose[2],pose[2]))
        if delta>self.observation_position_tolerance or rotation>self.observation_yaw_tolerance:
            raise ValueError('POSE_TF_INCONSISTENT position=%.4f yaw=%.4f'%(delta,rotation))
        calibration=self.observation_sensor_calibration
        if calibration:
            if len(calibration)!=4:raise ValueError('SENSOR_CALIBRATION_INVALID')
            if (np.linalg.norm(extrinsic[:2]-calibration[:2])>.005 or
                abs(laser.transform.translation.z-calibration[2])>.005 or
                abs(angle_delta(extrinsic[2],calibration[3]))>.01):raise ValueError('SENSOR_CALIBRATION_MISMATCH')
        co,si=math.cos(pose[2]),math.sin(pose[2])
        origin=[pose[0]+co*extrinsic[0]-si*extrinsic[1],pose[1]+si*extrinsic[0]+co*extrinsic[1],pose[2]+extrinsic[2]]
        evidence=ScanEvidence(msg,origin,self.observation_inf_is_free,self.observation_min_valid_beams,
                              self.observation_min_valid_fraction,self.observation_self_occlusion_sectors)
        return dict(evidence=evidence,base_pose=pose,scan=msg,receipt=receipt,
            detail=dict(reason=evidence.reason,scan_stamp=at,scan_frame=msg.header.frame_id,
                base_frame=self.observation_base_frame,base_pose=pose.tolist(),sensor_pose=origin,
                extrinsic_xy_yaw=extrinsic.tolist(),sensor_height=laser.transform.translation.z,
                calibration_verified=bool(calibration),pose_tf_position_error=delta,pose_tf_yaw_error=rotation,
                quality=evidence.quality))

    def get_observation(self):
        if not self.observation_guard_enabled:return None
        error='SCAN_MISSING'
        first_error=None
        timing={}
        if self.observation_scans:
            newest,received=self.observation_scans[-1]
            scan_time=newest.header.stamp.sec+newest.header.stamp.nanosec/1e9
            timing=dict(scan_stamp=scan_time,scan_frame=newest.header.frame_id,
                scan_header_age=self.get_clock().now().nanoseconds/1e9-scan_time,
                scan_receipt_age=time.monotonic()-received)
            try:
                quality=ScanEvidence(newest,[0.,0.,0.],self.observation_inf_is_free,
                    self.observation_min_valid_beams,self.observation_min_valid_fraction,self.observation_self_occlusion_sectors)
                if quality.reason!='OK':
                    return dict(detail=dict(timing,reason=quality.reason,quality=quality.quality))
            except ValueError as exc:return dict(detail=dict(timing,reason=str(exc)))
        # A slightly older synchronized scan may be used only inside the
        # fixed freshness deadline. Never fall back past a quality/pose fault.
        for msg,receipt in reversed(list(self.observation_scans)):
            try:
                snapshot=self.observation_at(msg,receipt)
                self.observation_last=snapshot
                return snapshot
            except ValueError as exc:
                error=str(exc)
                if first_error is None:first_error=error
                if not error.startswith(('TF_PENDING','POSE_BRACKET_PENDING')):break
        if first_error and first_error.startswith('TF_PENDING'):error='TF_UNAVAILABLE_OR_STALE '+first_error
        elif first_error and first_error.startswith('POSE_BRACKET_PENDING'):error='POSE_TIME_UNAVAILABLE '+first_error
        self.observation_last=dict(detail=dict(timing,reason=error))
        return self.observation_last

    def publish_observation(self,detail):
        if self.observation_guard_enabled:
            payload=dict(node=self.get_name(),steady=time.monotonic(),ros=self.get_clock().now().nanoseconds/1e9,**detail)
            self.observation_pub.publish(String(data=json.dumps(payload,allow_nan=False)))
