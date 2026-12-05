"""Fail-closed lift journey gate. IMU motion evidence never identifies a floor."""

import math
import uuid


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class LiftCycle:
    def __init__(self, freshness=1.5, wait_timeout=120., min_motion=2., stop_hold=1., exit_door_after_stop=False, auto_exit_after_stop_open=False, allow_closed_continuation=False, start_after_body_stop=False):
        for value in (freshness, wait_timeout, min_motion, stop_hold):
            if not finite(value) or value <= 0:
                raise ValueError('lift cycle durations must be finite and positive')
        self.freshness, self.wait_timeout = freshness, wait_timeout
        self.min_motion, self.stop_hold = min_motion, stop_hold
        if type(exit_door_after_stop) is not bool:
            raise ValueError('exit_door_after_stop must be boolean')
        if type(auto_exit_after_stop_open) is not bool:
            raise ValueError('auto_exit_after_stop_open must be boolean')
        if auto_exit_after_stop_open and not exit_door_after_stop:
            raise ValueError('automatic exit requires a fresh door observation after IMU stop')
        if type(allow_closed_continuation) is not bool:
            raise ValueError('allow_closed_continuation must be boolean')
        if allow_closed_continuation and not exit_door_after_stop:
            raise ValueError('closed continuation requires after-stop door observation')
        if type(start_after_body_stop) is not bool:
            raise ValueError('start_after_body_stop must be boolean')
        if start_after_body_stop and not exit_door_after_stop:
            raise ValueError('body-stop start requires after-stop door observation')
        self.start_after_body_stop = start_after_body_stop
        self.allow_closed_continuation = allow_closed_continuation
        self.auto_exit_after_stop_open = auto_exit_after_stop_open
        self.exit_door_after_stop = exit_door_after_stop
        self.evidence_after_ros = None
        self.stop_confirmed_at = None
        self.exit_door_observed_after_stop = False
        self.phase = 'IDLE'
        self.operation_id = ''
        self.leg_id = 0
        self.arrival_id = ''
        self.reason = 'NOT_BOARDED'
        self.confirmed = False
        self.source = None
        self.last_sequence = self.last_sample_sequence = -1
        self.last_received = self.last_stamp = None
        self.packet_state = None

    @property
    def active(self):
        return self.phase not in ('IDLE', 'COMPLETE')

    def arm(self, now, ros_now):
        self.operation_id = uuid.uuid4().hex
        self.phase, self.reason = 'WAIT_CLOSE', 'WAIT_CLOSED_DOOR'
        self.armed_at, self.armed_ros = now, ros_now
        self.leg_id = 0
        self.source = None
        self.last_received = self.last_stamp = None
        self.last_sequence = self.last_sample_sequence = -1
        self.was_open = False
        self.packet_state = None
        self._clear_leg()
        # arm() is called only after boarding and a new body-stop hold.
        # Neither closure nor an entry-time IMU event is a prerequisite.
        if self.start_after_body_stop:
            self.leg_id = 1
            self.evidence_after_ros = ros_now
            self.phase, self.reason = 'WAIT_LIFT_START', 'WAIT_FRESH_STOPPED_BASELINE_AFTER_BODY_STOP'

    def _clear_leg(self):
        self.arrival_id, self.confirmed = '', False
        self.direction = None
        self.motion_at = self.quiet_at = self.stop_ros = None
        self.braking = False
        self.ready_baseline = False
        self.stop_confirmed_at = None
        self.stop_confirmed_ros = None
        self.motion_received_at = None
        self.exit_door_observed_after_stop = False

    def fail(self, reason):
        self.phase, self.reason = 'FAULT', reason
        self.confirmed, self.arrival_id = False, ''

    def tick(self, now, ros_now, closed=False, opened=False, door_observed_at=None,
             door_sample_stamp_ros=None):
        if not self.active or self.phase == 'FAULT':
            return
        if now - self.armed_at >= self.wait_timeout:
            self.fail('LIFT_WAIT_TIMEOUT')
            return
        if ros_now < self.armed_ros:
            self.fail('LIFT_CLOCK_REVERSED')
            return
        if self.last_received is not None and (now - self.last_received > self.freshness
                or ros_now - self.last_stamp > self.freshness):
            self.fail('LIFT_IMU_STALE')
            return
        if self.last_received is None and now - self.armed_at > self.freshness:
            self.fail('LIFT_IMU_MISSING')
            return
        if self.phase == 'WAIT_CLOSE' and closed:
            self._clear_leg()
            self.leg_id += 1
            self.evidence_after_ros = ros_now
            self.phase, self.reason = 'WAIT_LIFT_START', 'WAIT_FRESH_STOPPED_BASELINE'
            self.was_open = False
        elif self.phase == 'WAIT_LIFT_START' and opened and not self.exit_door_after_stop:
            self._clear_leg()
            self.phase, self.reason = 'WAIT_CLOSE', 'REOPENED_WITHOUT_MOTION'
        elif self.phase == 'WAIT_LIFT_STOP' and opened and not self.exit_door_after_stop:
            self.fail('DOOR_OPEN_DURING_LIFT_MOTION')
        elif self.phase == 'WAIT_LIFT_STOP' and self.start_after_body_stop and opened:
            # STOPPED may precede completion of stop_hold. Such an OPEN is
            # display-only; a new observation after stop confirmation is needed.
            # An old boarding OPEN must not be mistaken for a moving-door event.
            if (self.packet_state != 'STOPPED_ESTIMATED'
                    and finite(door_observed_at) and self.motion_received_at < door_observed_at <= now
                    and now - door_observed_at <= self.freshness
                    and finite(door_sample_stamp_ros)
                    and self.motion_at < door_sample_stamp_ros <= ros_now + .1):
                self.fail('DOOR_OPEN_DURING_LIFT_MOTION')
        elif self.phase in ('WAIT_DESTINATION', 'READY_EXIT'):
            # Pre-stop door packets are display-only for this profile.
            if self.exit_door_after_stop and (self.stop_confirmed_at is None
                    or not finite(door_observed_at) or door_observed_at <= self.stop_confirmed_at
                    or not 0 <= now-door_observed_at <= self.freshness):
                return
            if self.start_after_body_stop and (not finite(door_sample_stamp_ros)
                    or not self.stop_confirmed_ros < door_sample_stamp_ros <= ros_now + .1
                    or ros_now - door_sample_stamp_ros > self.freshness):
                return
            if opened:
                self.exit_door_observed_after_stop = True
                self.was_open = True
                if self.auto_exit_after_stop_open and self.phase == 'WAIT_DESTINATION':
                    accepted = self.confirm(dict(operation_id=self.operation_id, leg_id=self.leg_id,
                        arrival_id=self.arrival_id, confirmed=True, stamp_ros=ros_now), now, ros_now)
                    if accepted:
                        self.reason = 'IMU_STOP_AND_OPEN_CONFIRMED_WAIT_EXIT'
            elif closed and self.was_open:
                self._clear_leg()
                self.leg_id += 1
                self.evidence_after_ros = ros_now
                self.was_open = False
                self.phase, self.reason = 'WAIT_LIFT_START', 'NEXT_LEG_NEEDS_NEW_EVIDENCE'

    def receive(self, p, now, ros_now, *, closed=False, door_observed_at=None, continuation_safe=False):
        if not self.active or self.phase == 'FAULT':
            return False
        try:
            if not isinstance(p, dict) or type(p.get('schema')) is not int or p['schema'] != 1:
                raise ValueError('LIFT_IMU_PROTOCOL')
            stamp, age = p['sample_stamp_ros'], p['sample_age_seconds']
            source = (p['monitor_id'], p['generation'], p['frame_id'])
            seq, sample_seq = p['sequence'], p['sample_sequence']
            if (not isinstance(source[0], str) or not source[0] or not isinstance(source[2], str)
                    or not source[2] or type(source[1]) is not int
                    or type(seq) is not int or type(sample_seq) is not int):
                raise ValueError('LIFT_IMU_PROTOCOL')
            if not finite(stamp) or not finite(age) or stamp <= 0 or age < 0:
                raise ValueError('LIFT_IMU_INVALID_TIME')
            # Old queued publications are ignored and cannot refresh a deadline.
            if stamp <= self.armed_ros:
                return False
            if stamp > ros_now + .1 or ros_now - stamp > self.freshness or age > self.freshness:
                raise ValueError('LIFT_IMU_STALE_STAMP')
            if self.source is not None and source != self.source:
                raise ValueError('LIFT_IMU_SOURCE_CHANGED')
            if seq <= self.last_sequence or sample_seq <= self.last_sample_sequence:
                return False
            if self.last_stamp is not None and stamp <= self.last_stamp:
                raise ValueError('LIFT_IMU_CLOCK_REVERSED')
            if self.last_received is not None and (now - self.last_received > self.freshness
                    or stamp - self.last_stamp > self.freshness):
                raise ValueError('LIFT_IMU_SAMPLE_GAP')
            state = p['state']
            valid_states = {'STOPPED_ESTIMATED'} | {
                f'{d}_{s}_ESTIMATED' for d in ('UP', 'DOWN')
                for s in ('ACCELERATING', 'CRUISING', 'BRAKING')}
            if p.get('calibrated') is not True or state not in valid_states:
                raise ValueError('LIFT_IMU_INDETERMINATE')
        except (KeyError, TypeError, ValueError) as error:
            self.fail(str(error))
            return False
        previous_state = self.packet_state
        self.source = source
        self.last_sequence, self.last_sample_sequence = seq, sample_seq
        self.last_received, self.last_stamp = now, stamp
        self.packet_state = state
        if self.phase == 'WAIT_CLOSE' or stamp <= self.evidence_after_ros:
            return True
        if self.phase == 'WAIT_LIFT_START':
            if state == 'STOPPED_ESTIMATED':
                self.ready_baseline = True
                self.reason = ('WAIT_ACCELERATION_AFTER_BODY_STOP' if self.start_after_body_stop
                               else 'WAIT_ACCELERATION_AFTER_CLOSED')
            elif state.endswith('_ACCELERATING_ESTIMATED') and self.ready_baseline:
                self.direction = state.split('_')[0]
                self.motion_at = stamp
                self.motion_received_at = now
                self.phase, self.reason = 'WAIT_LIFT_STOP', 'MOTION_STARTED'
            elif state != 'STOPPED_ESTIMATED':
                self.fail('LIFT_MOTION_WITHOUT_NEW_BASELINE')
        elif self.phase == 'WAIT_LIFT_STOP':
            if state == f'{self.direction}_BRAKING_ESTIMATED':
                self.braking = True
                self.quiet_at = None
            elif state in (f'{self.direction}_ACCELERATING_ESTIMATED',
                           f'{self.direction}_CRUISING_ESTIMATED'):
                # The existing detector stays BRAKING until its stop estimate.
                # Returning to acceleration/cruise requires new braking evidence.
                self.braking = False
                self.quiet_at = None
            elif state == 'STOPPED_ESTIMATED':
                if not self.braking or stamp - self.motion_at < self.min_motion:
                    self.fail('LIFT_STOP_WITHOUT_QUALIFIED_MOTION')
                else:
                    if self.quiet_at is None:
                        self.quiet_at = stamp
                    if stamp - self.quiet_at >= self.stop_hold:
                        self.phase, self.reason = 'WAIT_DESTINATION', 'WAIT_EXPLICIT_FLOOR_CONFIRMATION'
                        self.stop_ros = stamp
                        self.stop_confirmed_at = now
                        self.stop_confirmed_ros = ros_now
                        self.arrival_id = uuid.uuid4().hex
            else:
                self.fail('LIFT_DIRECTION_SEQUENCE_INVALID')
        elif self.phase in ('WAIT_DESTINATION', 'READY_EXIT') and state != 'STOPPED_ESTIMATED':
            if (self.allow_closed_continuation and self.phase == 'WAIT_DESTINATION'
                    and not self.confirmed and not self.was_open
                    and not self.exit_door_observed_after_stop
                    and previous_state == 'STOPPED_ESTIMATED'
                    and state.endswith('_ACCELERATING_ESTIMATED')
                    and closed is True and continuation_safe is True
                    and self.stop_confirmed_at is not None
                    and finite(door_observed_at)
                    and self.stop_confirmed_at < door_observed_at <= now
                    and now - door_observed_at <= self.freshness
                    and self.fresh(now, ros_now)):
                # A closed cabin can stop and move again before any exit was
                # authorized. Discard the old arrival; require a complete new
                # acceleration/braking/stop sequence. Keep the trip deadline.
                self._clear_leg()
                self.leg_id += 1
                self.evidence_after_ros = stamp
                self.direction = state.split('_')[0]
                self.motion_at = stamp
                self.motion_received_at = now
                self.phase, self.reason = 'WAIT_LIFT_STOP', 'MOTION_RESUMED_BEFORE_OPEN'
            else:
                self.fail('LIFT_MOVED_AFTER_STOP')
        return self.phase != 'FAULT'

    def confirm(self, p, now, ros_now):
        if self.phase != 'WAIT_DESTINATION' or not self.fresh(now, ros_now):
            return False
        if (not isinstance(p, dict) or p.get('confirmed') is not True
                or p.get('operation_id') != self.operation_id
                or type(p.get('leg_id')) is not int or p['leg_id'] != self.leg_id
                or not self.arrival_id or p.get('arrival_id') != self.arrival_id):
            return False
        stamp = p.get('stamp_ros')
        if not finite(stamp) or not self.stop_ros <= stamp <= ros_now + .1 or ros_now - stamp > self.freshness:
            return False
        self.confirmed = True
        self.phase, self.reason = 'READY_EXIT', 'FLOOR_CONFIRMED_WAIT_OPEN'
        return True

    def fresh(self, now, ros_now):
        return (self.last_received is not None and self.last_stamp is not None
                and 0 <= now - self.armed_at < self.wait_timeout and ros_now >= self.armed_ros
                and 0 <= now - self.last_received <= self.freshness
                and -.1 <= ros_now - self.last_stamp <= self.freshness)

    def can_exit(self, now, ros_now):
        return (self.phase == 'READY_EXIT' and self.confirmed
                and (not self.exit_door_after_stop or self.exit_door_observed_after_stop)
                and self.packet_state == 'STOPPED_ESTIMATED' and self.fresh(now, ros_now))

    def snapshot(self):
        return {k: getattr(self, k) for k in ('phase', 'reason', 'operation_id',
                'leg_id', 'arrival_id', 'confirmed', 'packet_state', 'last_stamp',
                'exit_door_after_stop', 'auto_exit_after_stop_open', 'allow_closed_continuation',
                'start_after_body_stop', 'evidence_after_ros',
                'stop_confirmed_at', 'exit_door_observed_after_stop')}
