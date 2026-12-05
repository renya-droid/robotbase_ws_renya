"""Versioned, goal-bound sweep decisions. No ROS commands or automatic reset."""
import hashlib
import json
import math
import numpy as np

GEOMETRY_FIELDS = '''door_left_x door_left_y door_right_x door_right_y elevator_inside_sign use_door_based_elevator use_elevator_polygon elevator_polygon grid_step safe_distance robot_front_length robot_rear_length robot_left_width robot_right_width footprint_sample_step static_wall_clearance use_unknown_shadow unknown_start_margin unknown_shadow_depth unknown_shadow_width map_wall_threshold elevator_local_x_min elevator_local_x_max elevator_local_y_min elevator_local_y_max use_door_front_forbidden door_front_local_x_min door_front_local_x_max door_front_local_y_min door_front_local_y_max use_exit_path_check exit_path_clearance exit_path_sample_step'''.split()

def geometry_signature(model):
    values = {key: getattr(model, key) for key in GEOMETRY_FIELDS}
    if getattr(model,'observation_profile',None) is not None:
        values['observation_profile']=model.observation_profile
    if getattr(model,'sweep_horizon_profile',None) is not None:
        values['sweep_horizon_profile']=model.sweep_horizon_profile
    values['map'] = hashlib.sha256(model.map_img.tobytes()).hexdigest()
    values['map_geometry'] = [model.resolution, model.origin_x, model.origin_y]
    return hashlib.sha256(json.dumps(values, sort_keys=True, allow_nan=False).encode()).hexdigest()

def path_identity(msg):
    if msg.header.frame_id != 'map' or not 1 <= len(msg.poses) <= 10000:
        raise ValueError('path frame or size')
    poses = []
    for p in msg.poses:
        q = p.pose.orientation
        a = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        poses.append([p.pose.position.x, p.pose.position.y, a])
    data = np.asarray(poses, dtype=float)
    if not np.isfinite(data).all():
        raise ValueError('nonfinite path')
    return (hashlib.sha256(np.round(data, 5).tobytes()).hexdigest()[:16],
            msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec)

class SweepGate:
    """Fail-closed policy; caller owns cancellation and the persistent stop."""
    def __init__(self, timeout=.6, startup=1.5, unavailable=.5, near=.65, far_wait=3.):
        self.timeout, self.startup = timeout, startup
        self.unavailable, self.near, self.far_wait = unavailable, near, far_wait
        self.boot = None
        self.sequence = -1
        self.received = None
        self.ready = False
        self.binding = None
        self.started = None
        self.last_current = None
        self.unknown_since = None
        self.far_since = None
        self.last_decision = 'NO_DATA'
        self.reject_reason = None
        self.last_evaluation = None

    def begin(self, now):
        self.started = now
        self.last_evaluation = None
        self.received = self.last_current = None
        self.unknown_since = self.far_since = None

    def ingest(self, packet, ctx, latest_path, now, ros_now):
        try:
            if packet['schema'] != 1 or packet['geometry'] != ctx['geometry']:
                raise ValueError('SCHEMA_OR_GEOMETRY')
            for key in ('owner_id', 'epoch', 'nav_token', 'nav_uuid'):
                if packet.get(key) != ctx.get(key):
                    raise ValueError('OLD_GOAL_OR_EPOCH')
            if packet.get('selected_goal') != ctx.get('goal'):
                raise ValueError('GOAL_TARGET_MISMATCH')
            age = ros_now - float(packet['issued_ros'])
            if not math.isfinite(age) or age < -.1 or age > .35:
                raise ValueError('STALE_EVALUATION')
            boot, seq = packet['boot_id'], packet['sequence']
            if not isinstance(boot, str) or type(seq) is not int:
                raise ValueError('BAD_SEQUENCE')
            if self.boot == boot and seq <= self.sequence:
                raise ValueError('REPLAYED_SEQUENCE')
            active = ctx['phase'] in ('NAV_ACTIVE', 'PENDING')
            if active and self.boot is not None and self.boot != boot:
                return 'SWEEP_MONITOR_RESTARTED'
            state = packet['state']
            if state not in ('CLEAR', 'NEAR_CLEAR_FAR_UNOBSERVED', 'BLOCKED', 'INDETERMINATE', 'INACTIVE'):
                raise ValueError('BAD_STATE')
            health = packet.get('health', {})
            if not isinstance(health, dict):
                raise ValueError('BAD_HEALTH')
            valid_sensors = all(isinstance(health.get(k), dict) and health[k].get('valid') is True for k in ('scan', 'pose'))
            reasons = packet.get('reasons', [])
            if not isinstance(reasons, list) or not all(isinstance(r, str) for r in reasons):
                raise ValueError('BAD_REASONS')
            self.boot, self.sequence = boot, seq
            self.received, self.ready = now, packet.get('ready') is True and valid_sensors
            self.reject_reason = None
            self.last_evaluation = dict(sequence=seq, state=state, reasons=list(reasons),
                                        issued_ros=packet['issued_ros'], received_steady=now,
                                        calculation_sec=packet.get('calculation_sec'),
                                        coverage=packet.get('coverage'), health=health)
            if not active or ctx['phase'] == 'PENDING':
                return None
            if state == 'INACTIVE':
                state = 'INDETERMINATE'
            # Goal blockage remains meaningful without a usable route, but
            # never accepts observations from another goal/generation.
            if valid_sensors and state == 'BLOCKED' and any(r.startswith('GOAL_BODY_') for r in reasons):
                self.last_decision = 'GOAL_BLOCKED'
                return 'SWEEP_GOAL_BLOCKED'
            current = latest_path is not None and (packet.get('plan_id'), packet.get('plan_stamp_ns')) == latest_path
            if not current or not valid_sensors or state == 'INDETERMINATE':
                self.unknown_since = now if self.unknown_since is None else self.unknown_since
                self.last_decision = 'UNAVAILABLE'
                return None
            self.last_current = now
            if state == 'NEAR_CLEAR_FAR_UNOBSERVED':
                from .sweep_horizon import stopping_distance
                profile=ctx.get('horizon_profile')
                coverage=packet.get('coverage',{})
                if (not profile or not isinstance(coverage,dict) or
                    coverage.get('near_bad') is not False or coverage.get('far_bad') is not True or
                    not isinstance(coverage.get('horizon_m'),(int,float)) or
                    not math.isclose(coverage['horizon_m'],stopping_distance(profile),abs_tol=1e-9)):
                    self.unknown_since=now if self.unknown_since is None else self.unknown_since
                    self.last_decision='UNAVAILABLE'
                    return None
            if state in ('CLEAR','NEAR_CLEAR_FAR_UNOBSERVED'):
                self.unknown_since = None
                self.far_since = None
                self.last_decision = state
                return None
            distance = packet.get('first_affected_distance_m')
            if not isinstance(distance, (int, float)) or not math.isfinite(distance) or distance < 0:
                self.unknown_since = now if self.unknown_since is None else self.unknown_since
                self.last_decision = 'UNAVAILABLE'
                return None
            self.unknown_since = None
            if distance <= self.near:
                self.last_decision = 'NEAR_BLOCKED'
                return 'SWEEP_NEAR_PATH_BLOCKED'
            self.far_since = now if self.far_since is None else self.far_since
            self.last_decision = 'FAR_REPLAN_WINDOW'
            return None
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            self.reject_reason = str(exc)
            return None

    def tick(self, now, active):
        if not active or self.started is None or now-self.started < self.startup:
            return None
        if self.received is None or now-self.received > self.timeout:
            return 'SWEEP_EVALUATION_TIMEOUT'
        if self.unknown_since is not None and now-self.unknown_since >= self.unavailable:
            return 'SWEEP_EVALUATION_UNAVAILABLE'
        if self.far_since is not None and now-self.far_since >= self.far_wait:
            return 'SWEEP_FAR_BLOCKED_PERSISTENT'
        return None
