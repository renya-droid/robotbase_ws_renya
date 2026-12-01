"""Accumulate sampled, observation-based clearance; no invented free-space values."""
from collections import Counter
import math


class MotionDistance:
    def __init__(self, max_gap_sec=.30):
        self.max_gap = max_gap_sec
        self.phases = {}

    def sample(self, phase, stamp=None, gap=None, reason='OK', points=0):
        s = self.phases.setdefault(phase, dict(polls=0, valid_scans=0, distance_samples=0,
            empty_scans=0, missing_polls=0, duplicate_scans=0, valid_observation_sec=0.,
            valid_distance_sec=0., minimum_m=None, first_stamp=None, last_stamp=None,
            reasons=Counter(), previous_valid=False, previous_distance=False))
        s['polls'] += 1
        if reason != 'OK':
            s['missing_polls'] += 1; s['reasons'][reason] += 1
            s['previous_valid'] = s['previous_distance'] = False
            return 'MISSING'
        if stamp is None or not math.isfinite(stamp) or stamp <= 0:
            raise ValueError('valid sample needs a positive finite scan stamp')
        if gap is not None and (not math.isfinite(gap) or gap < 0):
            raise ValueError('distance must be finite and nonnegative or missing')
        if s['last_stamp'] is not None and stamp <= s['last_stamp']:
            s['duplicate_scans'] += 1
            return 'DUPLICATE'
        dt = None if s['last_stamp'] is None else stamp-s['last_stamp']
        has_distance = gap is not None
        if dt is not None and dt <= self.max_gap:
            if s['previous_valid']: s['valid_observation_sec'] += dt
            if s['previous_distance'] and has_distance: s['valid_distance_sec'] += dt
        s['valid_scans'] += 1
        if has_distance:
            s['distance_samples'] += 1
            s['minimum_m'] = gap if s['minimum_m'] is None else min(s['minimum_m'], gap)
        else:
            s['empty_scans'] += 1
        if s['first_stamp'] is None: s['first_stamp'] = stamp
        s['last_stamp'] = stamp
        s['previous_valid'], s['previous_distance'] = True, has_distance
        return 'VALID' if has_distance else 'NO_OBSTACLE_POINTS'

    def summary(self):
        return {name: {k: dict(v) if k == 'reasons' else v for k,v in s.items()
                       if not k.startswith('previous_')} for name,s in self.phases.items()}
