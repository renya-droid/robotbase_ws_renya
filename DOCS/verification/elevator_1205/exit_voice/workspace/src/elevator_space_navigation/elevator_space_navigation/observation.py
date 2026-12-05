"""Explicit scan evidence and planar geometry. No ROS context or commands."""
import math
import numpy as np
from .terminal_sweep import OBSERVATION_MARGIN_M
from .door_plane import observation_plane

def angle_delta(a,b):
    return math.atan2(math.sin(a-b),math.cos(a-b))

def pose_vector(msg):
    p=msg.pose.pose;q=p.orientation
    values=np.array([p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
    if not np.isfinite(values).all() or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>1e-3:
        raise ValueError('INVALID_POSE')
    return values

class ScanEvidence:
    def __init__(self,scan,origin,inf_is_free=False,min_valid=30,min_fraction=.8,self_sectors=()):
        self.scan=scan;self.origin=np.array(origin,float)
        r=np.asarray(scan.ranges,float);self.ranges=r
        if (len(r)<2 or not np.isfinite([scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max]).all()
                or scan.angle_increment<=0 or scan.range_min<0 or scan.range_max<=scan.range_min):
            raise ValueError('INVALID_SCAN_METADATA')
        self.angles=scan.angle_min+np.arange(len(r))*scan.angle_increment
        finite=np.isfinite(r)&(r>=scan.range_min)&(r<=scan.range_max)
        inf=np.isposinf(r)
        self.valid=finite|(inf if inf_is_free else False)
        self.masked=np.zeros(len(r),bool)
        if len(self_sectors)%2:raise ValueError('INVALID_SELF_OCCLUSION_SECTORS')
        for lo,hi in zip(self_sectors[::2],self_sectors[1::2]):
            self.masked|=(self.angles>=lo)&(self.angles<=hi)
        self.valid&=~self.masked
        self.reach=np.where(finite,r,np.where(inf&inf_is_free,scan.range_max,0.))
        self.finite=finite&~self.masked
        self.quality=dict(beams=len(r),finite=int(finite.sum()),positive_inf=int(inf.sum()),
            nan=int(np.isnan(r).sum()),negative_inf=int(np.isneginf(r).sum()),
            out_of_range=int((np.isfinite(r)&~finite).sum()),self_occluded=int(self.masked.sum()),
            usable=int(self.valid.sum()),usable_fraction=float(self.valid.mean()),inf_is_free=inf_is_free)
        self.reason=('SCAN_ALL_NAN' if np.isnan(r).all() else
                     'SCAN_VALID_COUNT_LOW' if self.valid.sum()<min_valid else
                     'SCAN_VALID_FRACTION_LOW' if self.valid.mean()<min_fraction else 'OK')

    def points(self):
        a=self.angles+self.origin[2];r=self.ranges
        return np.stack([self.origin[0]+r[self.finite]*np.cos(a[self.finite]),
                         self.origin[1]+r[self.finite]*np.sin(a[self.finite])],axis=1)

    def coverage(self,points,margin=OBSERVATION_MARGIN_M,*,with_details=False):
        """0=unconfirmed (including insufficient margin), 1=free through margin,
        -1=an actual return at or before the target distance.

        This is sampled planar ray evidence, not a claim about an entire
        continuous 3-D cell or a prediction about future free space.
        """
        p=np.asarray(points,float).reshape(-1,2)
        d=p-self.origin[:2];distance=np.linalg.norm(d,axis=1)
        a=np.arctan2(d[:,1],d[:,0])-self.origin[2]
        a=np.arctan2(np.sin(a),np.cos(a))
        # Select the nearest existing beam, including scans whose endpoints
        # do not duplicate -pi/+pi. Out-of-FOV angles remain unknown.
        index=np.rint((a-self.scan.angle_min)/self.scan.angle_increment).astype(int)
        in_fov=(index>=0)&(index<len(self.ranges))
        index=np.clip(index,0,len(self.ranges)-1)
        offset=np.abs(np.arctan2(np.sin(a-self.angles[index]),np.cos(a-self.angles[index])))
        # Require a narrow ray neighbourhood; no interpolation across invalid bins.
        available=in_fov&self.valid[index]&(distance>=self.scan.range_min)&(distance*np.sin(offset)<=.02)
        status=np.zeros(len(p),dtype=np.int8)
        hit_before=available&(self.reach[index]<=distance)
        margin_short=available&(self.reach[index]>distance)&(self.reach[index]<distance+margin)
        status[hit_before]=-1
        # Preserve the original free-space predicate exactly. A return AFTER
        # a target, but before its required margin, does not prove occlusion
        # of that target. It also does not prove the required clearance.
        status[available&(self.reach[index]>=distance+margin)]=1
        if with_details:
            return status,dict(beam_indices=index.tolist(),available=available.tolist(),
                target_distance_m=distance.tolist(),beam_reach_m=self.reach[index].tolist(),
                hit_at_or_before_target=hit_before.tolist(),margin_unconfirmed=margin_short.tolist(),
                required_margin_m=float(margin))
        return status

def door_evidence(model,evidence,body_pose):
    """Current observation of BOTH sides and the calibrated door face.

    No previous OPEN, base-position exemption, or UNKNOWN override.
    """
    half=model.door_width*.5-model.door_detection_x_margin
    summary=dict(observed=0,open=0,closed=0,blocked=0,open_ratio=0.,closed_ratio=0.)
    diagnostic=dict(reason=evidence.reason,quality=evidence.quality,sensor_pose=evidence.origin.tolist(),base_pose=list(body_pose))
    if half<=0:return 'UNKNOWN',summary,dict(diagnostic,reason='INVALID_DOOR_APERTURE')
    plane=observation_plane(model,body_pose[:2])
    if plane is None:return 'UNKNOWN',summary,dict(diagnostic,reason='BODY_BETWEEN_DOOR_FACES')
    center=np.array(plane[:2])
    diagnostic['door_plane_offset_m']=plane[2]
    # Keep the existing opening margin and 0.40 m observation depth.
    n=max(6,math.ceil(2*half/.05));n+=n%2
    xs=np.linspace(-half,half,n)
    local=np.array([(x,y) for y in (-model.door_open_depth,0.,model.door_open_depth) for x in xs])
    world=center+local[:,0,None]*np.array([model.door_axis_x,model.door_axis_y])+local[:,1,None]*np.array([model.inside_axis_x,model.inside_axis_y])
    coverage,coverage_detail=evidence.coverage(world,with_details=True)
    diagnostic['coverage_evidence']=coverage_detail
    diagnostic.update(probes=world.tolist(),probe_local=local.tolist(),probe_status=coverage.tolist(),
        base_depth=model.world_to_elevator_local(*body_pose[:2])[1],
        sensor_depth=model.world_to_elevator_local(*evidence.origin[:2])[1])
    summary.update(observed=int(sum(coverage_detail['available'])),open=int((coverage==1).sum()),blocked=int((coverage==-1).sum()),
        margin_unconfirmed=int(sum(coverage_detail['margin_unconfirmed'])),unobserved=int(len(coverage)-sum(coverage_detail['available'])))
    summary['open_ratio']=summary['open']/len(coverage)
    hits=evidence.points()
    if len(hits):
        rel=hits-center
        hx=rel@np.array([model.door_axis_x,model.door_axis_y])
        hy=rel@np.array([model.inside_axis_x,model.inside_axis_y])
        # Filter ACTUAL hit coordinates, not only where a grazing ray
        # intersects the plane. Door frames outside this aperture do not
        # become false door-leaf observations.
        panel=(np.abs(hx)<=half)&(np.abs(hy)<=model.door_closed_band)
        summary['closed']=int(panel.sum())
        diagnostic['plane_hits']=hits[panel][:120].tolist()
        if panel.any():
            bins=np.unique(np.clip(((hx[panel]+half)/(2*half)*n).astype(int),0,n-1))
            ratio=len(bins)/n;summary['closed_ratio']=ratio
            state='CLOSED' if ratio>=model.door_closed_ratio else 'BLOCKED'
            return state,summary,dict(diagnostic,reason='RETURNS_IN_DOOR_SLAB',occupied_lateral_fraction=ratio)
    if evidence.reason!='OK':return 'UNKNOWN',summary,diagnostic
    if not np.all(coverage==1):
        reason=('PASSAGE_OCCLUDED' if np.any(coverage==-1) else
                'DOOR_TARGET_MARGIN_NOT_CONFIRMED' if any(coverage_detail['margin_unconfirmed']) else 'DOOR_TARGET_COVERAGE_LOW')
        return ('BLOCKED' if np.any(coverage==-1) else 'UNKNOWN'),summary,dict(diagnostic,reason=reason)
    return 'OPEN',summary,dict(diagnostic,reason='APERTURE_AND_BOTH_SIDES_OBSERVED_FREE')
