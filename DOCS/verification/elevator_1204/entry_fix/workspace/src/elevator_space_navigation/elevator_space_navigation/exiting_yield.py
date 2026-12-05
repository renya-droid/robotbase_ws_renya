"""Stationary scan tracking and sampled reverse corridor; no ROS or commands."""
from collections import deque
import math
import numpy as np


DEFAULTS = dict(exiting_yield_enabled=False, exiting_yield_return_to_wait=False,
                exiting_yield_return_position_tolerance_m=.08, exiting_yield_return_yaw_tolerance_rad=.08,
                exiting_yield_distance_m=.4,
                exiting_yield_speed_mps=.08, exiting_yield_clearance_m=.15,
                exiting_yield_min_points=4, exiting_yield_approach_m=.2,
                exiting_yield_confirm_sec=.5, exiting_yield_scan_max_age_sec=.3,
                exiting_yield_clear_sec=2., exiting_yield_timeout_sec=60.)


def validate_yield_settings(p):
    if type(p.get('exiting_yield_enabled', False)) is not bool:
        raise ValueError('exiting_yield_enabled must be boolean')
    if type(p.get('exiting_yield_return_to_wait', False)) is not bool:
        raise ValueError('exiting_yield_return_to_wait must be boolean')
    for key, default in DEFAULTS.items():
        if key in ('exiting_yield_enabled', 'exiting_yield_return_to_wait', 'exiting_yield_min_points'):
            continue
        v = p.get(key, default)
        if type(v) not in (float, int) or not math.isfinite(v) or v <= 0:
            raise ValueError(key+' must be finite and positive')
    n = p.get('exiting_yield_min_points', 4)
    if type(n) is not int or n < 3:
        raise ValueError('exiting_yield_min_points must be an integer >= 3')
    if p.get('exiting_yield_distance_m', .4) > .6 or p.get('exiting_yield_speed_mps', .08) > .1:
        raise ValueError('yield backup is limited to 0.6 m and 0.1 m/s')
    if p.get('exiting_yield_clearance_m', .15) < .1:
        raise ValueError('yield clearance must be at least 0.1 m')
    if (p.get('exiting_yield_return_position_tolerance_m', .08) > .15
            or p.get('exiting_yield_return_yaw_tolerance_rad', .08) > .15):
        raise ValueError('yield return position/yaw tolerance must be <= 0.15')
    if p.get('exiting_yield_return_to_wait', False) and not p.get('exiting_yield_enabled', False):
        raise ValueError('yield return requires exiting_yield_enabled')
    if p.get('exiting_yield_enabled', False) and not all(p.get(k, True) for k in (
            'stop_latching_enabled', 'lift_cycle_enabled', 'use_door_based_elevator',
            'use_exiting_person_wait')):
        raise ValueError('yield requires lift/body-stop, door geometry, person wait and stop lock')
    if p.get('exiting_yield_enabled', False) and p.get('sweep_monitor_enabled', False):
        raise ValueError('yield BackUp has no Nav2 path; path-based sweep monitoring is unsupported')


def clusters(points, min_points, gap=.18):
    """Separate connected groups; never average unrelated doorway occupants."""
    p = np.asarray(points, float).reshape(-1, 2)
    p = p[np.isfinite(p).all(axis=1)]
    remaining = np.ones(len(p), dtype=bool)
    result = []
    while remaining.any():
        seed = int(np.flatnonzero(remaining)[0])
        remaining[seed] = False
        component, pending = [seed], [seed]
        while pending:
            i = pending.pop()
            adjacent = np.flatnonzero(remaining & (np.sum((p-p[i])**2, axis=1) <= gap*gap)).tolist()
            remaining[adjacent] = False
            pending.extend(adjacent); component.extend(adjacent)
        q = p[component]
        # Door leaves/walls are generally broad. This remains an obstacle
        # motion heuristic, not a person classifier.
        if len(q) >= min_points and np.ptp(q[:, 0]) <= .7 and np.ptp(q[:, 1]) <= .8:
            result.append(q.mean(axis=0))
    return result


class DoorApproach:
    def __init__(self, min_points=4, approach=.2, confirm=.5, max_gap=.3):
        self.min_points, self.approach, self.confirm, self.max_gap = min_points, approach, confirm, max_gap
        self.reset()

    def reset(self):
        self.tracks = []
        self.last_stamp = self.base_pose = None

    def observe(self, points, stamp, base_pose):
        if not math.isfinite(stamp) or stamp <= 0:
            self.reset(); return None
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return None  # A repeated scan cannot supply elapsed motion evidence.
        pose = np.asarray(base_pose, float)
        if pose.shape != (3,) or not np.isfinite(pose).all():
            self.reset(); return None
        if self.last_stamp is not None:
            yaw_delta = math.atan2(math.sin(pose[2]-self.base_pose[2]), math.cos(pose[2]-self.base_pose[2]))
            if (stamp-self.last_stamp > self.max_gap
                    or np.linalg.norm(pose[:2]-self.base_pose[:2]) > .05 or abs(yaw_delta) > .05):
                self.reset()
        self.base_pose = pose if self.base_pose is None else self.base_pose
        p = np.asarray(points, float).reshape(-1, 2)
        # Start tracking in the cabin. Ignore the moving leaf in the door slab
        # and objects already outside travelling past the door.
        p = p[(p[:, 1] >= .15) & (p[:, 1] <= 1.8)]
        centers = clusters(p, self.min_points)
        old, updated, event = list(self.tracks), [], None
        for center in centers:
            eligible = [h for h in old if np.linalg.norm(center-h[-1][1]) <= 2.*(stamp-h[-1][0])+.03
                        and abs(center[0]-h[-1][1][0]) <= .18]
            if eligible:
                history = min(eligible, key=lambda h: np.linalg.norm(center-h[-1][1]))
                old = [h for h in old if h is not history]
                # Moving away or lateral jumps invalidate the approach history.
                if center[1] > history[-1][1][1]+.03:
                    history = deque()
            else:
                history = deque()
            history.append((stamp, center))
            while history and stamp-history[0][0] > max(1.5, self.confirm*2.):
                history.popleft()
            updated.append(history)
            start_t, start = history[0]
            toward = start[1]-center[1]
            if (len(history) >= 4 and stamp-start_t >= self.confirm
                    and toward >= self.approach and center[1] <= .8
                    and abs(center[0]-start[0]) <= toward):
                event = dict(depth_m=float(center[1]), approach_m=float(toward),
                             observed_sec=stamp-start_t, samples=len(history))
        self.last_stamp, self.tracks = stamp, updated
        return event


def reverse_samples(front, rear, left, right, distance, clearance):
    return straight_samples(front, rear, left, right, -distance, clearance)


def straight_samples(front, rear, left, right, distance, clearance):
    """Signed straight travel's newly swept area and clearance ring, in body frame."""
    xs = np.linspace(-rear+min(0., distance)-clearance, front+max(0., distance)+clearance,
                     math.ceil((front+rear+abs(distance)+2*clearance)/.04)+1)
    ys = np.linspace(-right-clearance, left+clearance,
                     math.ceil((left+right+2*clearance)/.04)+1)
    return np.array([(x, y) for x in xs for y in ys
                     if x < -rear or x > front or y < -right or y > left])


def reverse_observed_free(evidences, points, dimensions, distance, clearance):
    return straight_observed_free(evidences, points, dimensions, -distance, clearance)


def straight_observed_free(evidences, points, dimensions, distance, clearance):
    """Unknown rays never become free. Either sensor may supply coverage;
    actual upper or foot-level hits in the swept area always veto the move.
    """
    front, rear, left, right = dimensions
    free = np.zeros(len(points), dtype=bool)
    for evidence in evidences:
        free |= evidence.coverage(points) == 1
        hits = evidence.points()
        if len(hits):
            x, y = hits[:, 0], hits[:, 1]
            swept = ((-rear+min(0., distance)-clearance <= x)
                     & (x <= front+max(0., distance)+clearance)
                     & (-right-clearance <= y) & (y <= left+clearance))
            current_body = ((-rear <= x) & (x <= front) & (-right <= y) & (y <= left))
            if np.any(swept & ~current_body):
                return False
    return bool(len(points) and free.all())
