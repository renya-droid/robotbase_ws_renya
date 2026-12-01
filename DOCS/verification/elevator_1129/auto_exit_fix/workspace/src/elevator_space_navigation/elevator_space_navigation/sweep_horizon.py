"""Opt-in simulation stopping envelope; no assumption that distant unknown is free."""
import math

DEFAULTS = dict(sweep_horizon_enabled=False, sweep_horizon_speed_bound=.2,
                sweep_horizon_deceleration=.4, sweep_horizon_latency_sec=1.40,
                sweep_horizon_distance_margin=.10)

def setup_horizon(node):
    values={}
    for key,default in DEFAULTS.items():
        node.declare_parameter(key,default)
        values[key]=node.get_parameter(key).value
    node.sweep_horizon_profile=values if values['sweep_horizon_enabled'] else None
    if node.sweep_horizon_profile:
        stopping_distance(node.sweep_horizon_profile)
    return node.sweep_horizon_profile

def stopping_distance(profile):
    v=profile['sweep_horizon_speed_bound'];a=profile['sweep_horizon_deceleration']
    latency=profile['sweep_horizon_latency_sec'];margin=profile['sweep_horizon_distance_margin']
    if any(not math.isfinite(x) or x<=0 for x in (v,a,latency,margin)):
        raise ValueError('invalid stopping envelope')
    return v*latency+v*v/(2*a)+margin

def assess_coverage(evidence,points,arcs,horizon=None):
    """Retain all unknown intervals; only near-interval failure requires stopping.

    Each pose includes a sampled oriented, inflated body. Arc distance refers to
    body reference position; thus the forward body extent is included separately
    in points, not subtracted from the stopping distance.
    """
    import numpy as np
    values=evidence.coverage(points.reshape(-1,2)).reshape(points.shape[:2])
    bad=np.any(values!=1,axis=1)
    near=np.ones(len(arcs),bool) if horizon is None else arcs<=horizon+.025
    intervals=[]
    for i in np.flatnonzero(bad):
        record=dict(start_m=float(arcs[i]),end_m=float(arcs[i]),
                    unobserved=int((values[i]==0).sum()),occluded=int((values[i]==-1).sum()))
        if intervals and i>0 and bad[i-1]:
            intervals[-1]['end_m']=record['end_m']
            for key in ('unobserved','occluded'):intervals[-1][key]+=record[key]
        else:intervals.append(record)
    return dict(tested=int(values.size),free=int((values==1).sum()),
                unobserved=int((values==0).sum()),occluded=int((values==-1).sum()),
                near_bad=bool(np.any(bad&near)),far_bad=bool(np.any(bad&~near)),
                horizon_m=horizon,intervals=intervals,
                first_bad_distance_m=None if not bad.any() else float(arcs[np.flatnonzero(bad)[0]]),
                unobserved_examples=points[values==0][:12].tolist(),
                occluded_examples=points[values==-1][:12].tolist())
