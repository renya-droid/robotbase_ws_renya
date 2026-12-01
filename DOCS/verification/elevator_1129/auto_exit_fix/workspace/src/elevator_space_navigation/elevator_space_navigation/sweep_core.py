"""Read-only sweep assessment; no action client and no motion publisher."""
import hashlib, math, time
import numpy as np
from .observation import ScanEvidence
from .terminal_sweep import padded_samples, BODY_PADDING_M
from .sweep_horizon import assess_coverage, stopping_distance

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

def interpolate(path,ds=.025,da=.04):
    """Include segment endpoints and in-place turns; shortest yaw arc."""
    result=[path[0]]
    for a,b in zip(path,path[1:]):
        delta=math.atan2(math.sin(b[2]-a[2]),math.cos(b[2]-a[2]));n=max(1,math.ceil(math.hypot(b[0]-a[0],b[1]-a[1])/ds),math.ceil(abs(delta)/da))
        result.extend([a[0]+(b[0]-a[0])*j/n,a[1]+(b[1]-a[1])*j/n,a[2]+delta*j/n] for j in range(1,n+1))
    return np.asarray(result)

def forward_suffix(path,position,previous_progress=None):
    p=np.asarray(path,float);xy=np.asarray(position[:2]);d=p[1:,:2]-p[:-1,:2];lengths=np.linalg.norm(d,axis=1);s=np.r_[0.,np.cumsum(lengths)]
    if len(p)==1:return p.copy(),dict(progress=0.,distance=float(np.linalg.norm(p[0,:2]-xy)),ambiguous=False)
    t=np.divide(np.sum((xy-p[:-1,:2])*d,axis=1),lengths**2,out=np.zeros(len(d)),where=lengths>1e-10);t=np.clip(t,0,1);projections=p[:-1,:2]+t[:,None]*d;dist=np.linalg.norm(projections-xy,axis=1);idx=int(np.argmin(dist));progress=float(s[idx]+t[idx]*lengths[idx])
    near=np.where(dist<dist[idx]+.03)[0];ambiguous=bool(any(abs(s[j]+t[j]*lengths[j]-progress)>.6 for j in near))
    delta=math.atan2(math.sin(p[idx+1,2]-p[idx,2]),math.cos(p[idx+1,2]-p[idx,2]));start=np.r_[projections[idx],p[idx,2]+t[idx]*delta]
    suffix=np.vstack([start,p[idx+1:]])
    regression=previous_progress is not None and progress<previous_progress-.10
    return suffix,dict(progress=progress,distance=float(dist[idx]),ambiguous=ambiguous,regression=regression)

def navfn_orientations(p):
    """NavFn supplies position paths with placeholder intermediate yaw=0.
    Derive chord headings for sweep assessment, retain the goal quaternion.
    Raw messages are always retained in MCAP; these are not predicted poses.
    """
    p=p.copy()
    if len(p)<2:return p
    ss=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1))]
    for i in range(len(p)-1):
        lo=max(0,int(np.searchsorted(ss,ss[i]-.10,side='left'))-1)
        hi=min(len(p)-1,int(np.searchsorted(ss,ss[i]+.10,side='right')))
        d=p[hi,:2]-p[lo,:2]
        if np.linalg.norm(d)>1e-8:p[i,2]=math.atan2(d[1],d[0])
    return p

class SweepCore:
    period=.10
    timeouts={'scan':1.,'pose':2.,'plan':2.5,'controller_plan':1.5}
    def __init__(self, model):
        self.m=model;self.inputs={};self.context=None;self.plan_revision=0;self.plan_id=None;self.progress=None;self.plan=None;self.nav_statuses=[];self.observation=None
        self.front=float(self.m.robot_front_length);self.rear=float(self.m.robot_rear_length);self.left=float(self.m.robot_left_width);self.right=float(self.m.robot_right_width);self.shadow_margin=BODY_PADDING_M;self.clearance=self.m.safe_distance
        # Override none of the original classifier or area thresholds.
        self.local_samples=padded_samples(self.front,self.rear,self.left,self.right)
    def receive(self,name,msg,receipt,ros_stamp=None):
        self.inputs[name]=dict(msg=msg,receipt=receipt,stamp=stamp(msg) if ros_stamp is None else ros_stamp)
    def set_context(self,ctx):
        changed=self.context is None or self.context.get('goal_id')!=ctx.get('goal_id') or self.context.get('phase')!=ctx.get('phase')
        self.context=ctx
        if changed:self.inputs.pop('plan',None);self.inputs.pop('controller_plan',None);self.plan=None;self.plan_id=None;self.progress=None
    def set_plan(self,msg,receipt):
        if not self.context or self.context.get('phase')!='NAV_ACTIVE':return
        if msg.header.frame_id!='map' or stamp(msg)<self.context['stamp']-.05:return
        p=np.array([[x.pose.position.x,x.pose.position.y,yaw(x.pose.orientation)] for x in msg.poses])
        if not len(p) or not np.isfinite(p).all() or len(p)>10000:return
        if np.linalg.norm(p[-1,:2]-np.array(self.context['goal'][:2]))>.55:return
        digest=hashlib.sha256(np.round(p,5).tobytes()).hexdigest()[:16]
        if digest!=self.plan_id:self.progress=None
        self.plan_id=digest;self.plan=navfn_orientations(p);self.plan_revision+=1;self.receive('plan',msg,receipt)
    def health(self,now,ros_now):
        out={}
        for name,timeout in self.timeouts.items():
            item=self.inputs.get(name)
            if item is None:out[name]=dict(valid=False,reason='MISSING');continue
            age=now-item['receipt'];sa=ros_now-item['stamp'];reason='OK'
            if age>timeout:reason='STALE_RECEIPT'
            elif sa>timeout:reason='STALE_STAMP'
            elif sa<-.1:reason='FUTURE_STAMP'
            elif item['stamp']<=0:reason='INVALID_STAMP'
            out[name]=dict(valid=reason=='OK',reason=reason,receipt_age=age,stamp_age=sa,limit=timeout)
        return out
    def unknown(self,points,shadows):
        p=np.asarray(points).reshape(-1,2);ans=np.zeros(len(p),bool)
        if not shadows:return ans
        m=self.m;d=p-[getattr(m,'scan_origin_x',m.robot_x),getattr(m,'scan_origin_y',m.robot_y)];r=np.hypot(d[:,0],d[:,1]);a=np.arctan2(d[:,1],d[:,0])-getattr(m,'scan_origin_yaw',m.robot_yaw);hr=np.array([s['hit_range'] for s in shadows]);ha=np.array([s['scan_angle'] for s in shadows])
        for i in range(0,len(p),512):
            rr=r[i:i+512,None];ans[i:i+512]=np.any((np.abs(rr*np.sin(a[i:i+512,None]-ha))<=m.unknown_shadow_width)&(rr>hr+m.unknown_start_margin)&(rr<=hr+m.unknown_shadow_depth),axis=1)
        return ans
    def body_points(self,poses):
        a=np.asarray(poses);co=np.cos(a[:,2,None]);si=np.sin(a[:,2,None]);f=self.local_samples[:,0];l=self.local_samples[:,1]
        return np.stack([a[:,0,None]+co*f-si*l,a[:,1,None]+si*f+co*l],axis=2)
    def check_sweep(self,poses,obstacles,shadows):
        a=np.asarray(poses);o=np.asarray(obstacles).reshape(-1,2);hit_o=np.zeros(len(a),bool);minimum=None
        if len(o):
            d=o[None,:,:]-a[:,None,:2];co=np.cos(a[:,2,None]);si=np.sin(a[:,2,None]);f=co*d[:,:,0]+si*d[:,:,1];l=-si*d[:,:,0]+co*d[:,:,1]
            fg=np.maximum(np.maximum(-self.rear-f,0),f-self.front);lg=np.maximum(np.maximum(-self.right-l,0),l-self.left);gap=np.hypot(fg,lg);hit_o=np.any(gap<self.clearance,axis=1);minimum=float(gap.min())
        points=self.body_points(a);hit_u=self.unknown(points.reshape(-1,2),shadows).reshape(len(a),-1).any(axis=1)
        first=np.where(hit_o|hit_u)[0]
        return dict(obstacle=bool(hit_o.any()),shadow=bool(hit_u.any()),first_affected_pose=(int(first[0]) if len(first) else None),sampled_poses=len(a),body_samples=int(np.prod(points.shape[:2])),minimum_obstacle_body_gap=minimum)
    def evaluate(self,now,ros_now):
        begin=time.monotonic();ctx=self.context
        result=dict(steady=now,ros_stamp=ros_now,state='INACTIVE',reasons=[],goal_id=None if ctx is None else ctx.get('goal_id'),nav_uuid=None if ctx is None else ctx.get('nav_uuid'),plan_id=self.plan_id,plan_revision=self.plan_revision,orientation_policy='NavFn position path: derived chord headings; raw orientations recorded separately')
        if ctx is None or ctx.get('phase')!='NAV_ACTIVE':return result
        health=self.health(now,ros_now);result['health']=health
        sensor_bad=[k+':'+v['reason'] for k,v in health.items() if k in ('scan','pose') and not v['valid']]
        if sensor_bad:result.update(state='INDETERMINATE',reasons=sensor_bad);return result
        if abs(self.inputs['scan']['stamp']-self.inputs['pose']['stamp'])>.25:
            result.update(state='INDETERMINATE',reasons=['SCAN_POSE_TIME_SKEW']);return result
        pm=self.inputs['pose']['msg'];ps=pm.pose.pose;pose=np.array([ps.position.x,ps.position.y,yaw(ps.orientation)])
        if pm.header.frame_id!='map' or (self.observation is None and self.inputs['scan']['msg'].header.frame_id!='base_footprint'):result.update(state='INDETERMINATE',reasons=['UNSUPPORTED_INPUT_FRAME']);return result
        
        if not np.isfinite(pose).all():return dict(result,state='INDETERMINATE',reasons=['NONFINITE_POSE'])
        try:
            evidence=self.observation or ScanEvidence(self.inputs['scan']['msg'],pose)
        except ValueError as exc:return dict(result,state='INDETERMINATE',reasons=[str(exc)])
        result['scan_quality']=evidence.quality
        if evidence.reason!='OK':return dict(result,state='INDETERMINATE',reasons=[evidence.reason])
        self.m.scan_origin_x,self.m.scan_origin_y,self.m.scan_origin_yaw=evidence.origin
        self.m.robot_x,self.m.robot_y,self.m.robot_yaw=evidence.origin
        self.m.latest_scan=evidence.scan
        obstacles,shadows=self.m.get_dynamic_obstacles()
        self.m.robot_x,self.m.robot_y,self.m.robot_yaw=pose
        goal=self.check_sweep(np.array([ctx['goal']]),obstacles,shadows)
        goal_reasons=[]
        if goal['obstacle']:goal_reasons.append('GOAL_BODY_OBSTACLE')
        if goal['shadow']:goal_reasons.append('GOAL_BODY_ESTIMATED_SHADOW')
        result.update(goal=goal,obstacle_points=obstacles,estimated_shadow_rays=shadows,current_pose=pose.tolist(),selected_goal=ctx['goal'],scan_stamp=stamp(self.inputs['scan']['msg']),pose_stamp=stamp(pm))
        def unavailable(reasons):
            result.update(state='BLOCKED' if goal_reasons else 'INDETERMINATE',reasons=goal_reasons+reasons,calculation_sec=time.monotonic()-begin)
            return result
        bad=[k+':'+v['reason'] for k,v in health.items() if k not in ('scan','pose') and not v['valid']]
        if bad:return unavailable(bad)
        status_map={uuid:status for uuid,status in self.nav_statuses};active=[uuid for uuid,status in self.nav_statuses if status in (1,2)]
        if len(active)>1 or (status_map and status_map.get(ctx.get('nav_uuid')) not in (1,2)):return unavailable(['NAV_GOAL_ID_NOT_ACTIVE_OR_AMBIGUOUS'])
        used=self.inputs['controller_plan']['msg']
        # The ROS adapter transforms controller poses into map at their stamp.
        if used.header.frame_id != 'map' or stamp(used)<ctx['stamp']-.05:return unavailable(['CONTROLLER_PATH_FRAME_OR_EPOCH'])
        used_xy=np.array([[p.pose.position.x,p.pose.position.y] for p in used.poses])
        if not len(used_xy):return unavailable(['EMPTY_CONTROLLER_PATH'])
        coherence=float(np.min(np.linalg.norm(used_xy[:,None,:]-self.plan[None,:,:2],axis=2),axis=1).max());result['controller_path_max_offset_m']=coherence
        if coherence>.25:return unavailable(['CONTROLLER_PLAN_NOT_COHERENT'])
        suffix,projection=forward_suffix(self.plan,pose,self.progress);result['projection']=projection
        if projection['distance']>.4 or projection['ambiguous'] or projection.get('regression'):return unavailable(['PATH_ASSOCIATION_AMBIGUOUS'])
        self.progress=projection['progress'];future=interpolate(np.vstack([pose,suffix]))
        if len(future)>2000:return unavailable(['SWEEP_SIZE_LIMIT'])
        route=self.check_sweep(future,obstacles,shadows);first=route['first_affected_pose'];distance=None if first is None else float(np.linalg.norm(np.diff(future[:first+1,:2],axis=0),axis=1).sum());result['first_affected_distance_m']=distance;reasons=list(goal_reasons)
        if route['obstacle']:reasons.append('FORWARD_PATH_OBSTACLE')
        if route['shadow']:reasons.append('FORWARD_PATH_ESTIMATED_SHADOW')
        result.update(state='BLOCKED' if reasons else 'CLEAR',reasons=reasons,route=route,plan_stamp=self.inputs['plan']['stamp'],forward_sweep_poses=future.tolist(),calculation_sec=time.monotonic()-begin)
        # Coverage must also be checked when a distant obstacle exists.
        arcs=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(future[:,:2],axis=0),axis=1))]
        poses=np.vstack([future,np.array([ctx['goal']])])
        arcs=np.r_[arcs,arcs[-1]]
        profile=getattr(self.m,'sweep_horizon_profile',None)
        horizon=None if profile is None else stopping_distance(profile)
        coverage=assess_coverage(evidence,self.body_points(poses),arcs,horizon)
        result['coverage']=coverage
        if coverage['near_bad'] and not goal_reasons:
            result.update(state='INDETERMINATE',reasons=['SWEEP_TARGET_NOT_OBSERVED_FREE'])
        elif coverage['far_bad'] and not reasons:
            result.update(state='NEAR_CLEAR_FAR_UNOBSERVED',reasons=['DISTANT_COVERAGE_DEFERRED'])
        result['calculation_sec']=time.monotonic()-begin
        return result
