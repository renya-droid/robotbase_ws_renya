"""Optional subscriber-to-existing-stop link. Never clears a stop or goal."""
import json
import math
import time
import uuid
from nav_msgs.msg import Path
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from .sweep_protocol import SweepGate, geometry_signature, path_identity

class SweepStopLink:
    def setup_sweep_link(self):
        from .sweep_horizon import setup_horizon
        setup_horizon(self)
        defaults = dict(sweep_monitor_enabled=False, sweep_monitor_record_only=False,
                        sweep_monitor_timeout_sec=.6, sweep_monitor_startup_grace_sec=1.5,
                        sweep_monitor_unavailable_sec=.5, sweep_monitor_near_distance=.65,
                        sweep_monitor_far_wait_sec=3.)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
            setattr(self, name, self.get_parameter(name).value)
        for key in defaults:
            if key.endswith('_sec') or key.endswith('_distance'):
                if not math.isfinite(getattr(self, key)) or getattr(self, key) <= 0:
                    raise ValueError(key + ' must be positive and finite')
        self.sweep_io = self.sweep_monitor_enabled or self.sweep_monitor_record_only
        self.sweep_owner_id = uuid.uuid4().hex
        self.sweep_geometry = None
        self.sweep_target = None
        self.sweep_latest_path = None
        self.sweep_issued_ros = None
        self.sweep_last_context_at = None
        self.sweep_gate = SweepGate(self.sweep_monitor_timeout_sec, self.sweep_monitor_startup_grace_sec,
                                    self.sweep_monitor_unavailable_sec, self.sweep_monitor_near_distance,
                                    self.sweep_monitor_far_wait_sec)
        if self.sweep_io:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.sweep_context_pub = self.create_publisher(String, '/elevator_motion_context', qos)
            self.sweep_eval_sub = self.create_subscription(String, '/elevator_sweep_evaluation', self.sweep_evaluation_callback, 10, callback_group=self.safety_group)
            self.sweep_plan_sub = self.create_subscription(Path, '/plan', self.sweep_path_callback, 10, callback_group=self.safety_group)

    def sweep_context(self):
        if not self.sweep_io:
            return None
        if self.sweep_geometry is None:
            self.sweep_geometry = geometry_signature(self)
        phase = ('STOPPED' if self.stop_active else 'PENDING' if self.nav_pending else
                 'NAV_ACTIVE' if self.active_goal_handle is not None and not self.nav_terminal else 'IDLE')
        return dict(schema=1, owner_id=self.sweep_owner_id, geometry=self.sweep_geometry,
                    epoch=self.motion_epoch, nav_token=self.nav_token,
                    nav_uuid=None if self.nav_goal_uuid is None else self.nav_goal_uuid.hex(),
                    phase=phase, stamp=self.sweep_issued_ros or self.get_clock().now().nanoseconds/1e9,
                    horizon_profile=self.sweep_horizon_profile, goal=self.sweep_target, goal_id=f'{self.sweep_owner_id}:{self.nav_token}:{self.motion_epoch}')

    def sweep_publish_context(self):
        if self.sweep_io:
            self.sweep_context_pub.publish(String(data=json.dumps(self.sweep_context(), allow_nan=False)))

    def sweep_admission_ready(self):
        if not self.sweep_monitor_enabled:
            return True
        gate = self.sweep_gate
        return gate.ready and gate.received is not None and time.monotonic()-gate.received <= gate.timeout

    def sweep_navigation_begin(self, pose):
        if not self.sweep_io:
            return
        q = pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.sweep_target = [pose.pose.position.x, pose.pose.position.y, yaw]
        self.sweep_issued_ros = self.get_clock().now().nanoseconds/1e9
        self.sweep_latest_path = None
        self.sweep_gate.begin(time.monotonic())
        self.sweep_publish_context()

    def sweep_path_callback(self, msg):
        with self.motion_lock:
            if self.stop_active or not self.navigation_unresolved() or self.sweep_target is None:
                return
            try:
                ident = path_identity(msg)
                if ident[1]/1e9 < self.sweep_issued_ros-.05:
                    return
                p = msg.poses[-1].pose.position
                if math.hypot(p.x-self.sweep_target[0], p.y-self.sweep_target[1]) > .55:
                    return
                if self.sweep_latest_path is not None and ident[1] < self.sweep_latest_path[1]:
                    return
                self.sweep_latest_path = ident
            except ValueError:
                return

    def sweep_evaluation_callback(self, msg):
        with self.motion_lock:
            if not self.sweep_io:
                return
            try:
                packet = json.loads(msg.data)
                if not isinstance(packet, dict):
                    return
                reason = self.sweep_gate.ingest(packet, self.sweep_context(), self.sweep_latest_path,
                                                time.monotonic(), self.get_clock().now().nanoseconds/1e9)
            except (ValueError, TypeError):
                return
            rejection = self.sweep_gate.reject_reason
            if rejection and rejection != getattr(self, 'sweep_logged_rejection', None):
                self.safety_event('sweep_evaluation_rejected', reason_code=rejection, evaluation_epoch=packet.get('epoch'))
            self.sweep_logged_rejection = rejection
            decision = self.sweep_gate.last_decision
            if decision != getattr(self, 'sweep_logged_decision', None):
                self.sweep_logged_decision = decision
                self.safety_event('sweep_decision', decision=decision,
                                  evaluation_sequence=packet.get('sequence'),
                                  evaluation_state=packet.get('state'),
                                  evaluation_reasons=packet.get('reasons'),
                                  evaluation_issued_ros=packet.get('issued_ros'),
                                  evaluation_calculation_sec=packet.get('calculation_sec'),
                                  first_distance=packet.get('first_affected_distance_m'))
            if self.sweep_monitor_enabled and not self.stop_active and reason:
                self.request_motion_stop(reason)

    def sweep_watchdog(self):
        if not self.sweep_io:
            return
        self.sweep_publish_context()
        if self.sweep_monitor_enabled and not self.stop_active:
            reason = self.sweep_gate.tick(time.monotonic(), self.navigation_unresolved() or self.goal_sent)
            if reason:
                self.request_motion_stop(reason)

    def sweep_snapshot(self):
        gate = self.sweep_gate
        return dict(enabled=self.sweep_monitor_enabled, record_only=self.sweep_monitor_record_only,
                    latest_path=self.sweep_latest_path, last_decision=gate.last_decision,
                    reject_reason=gate.reject_reason,
                    last_evaluation=gate.last_evaluation,
                    receipt_age=None if gate.received is None else time.monotonic()-gate.received)
