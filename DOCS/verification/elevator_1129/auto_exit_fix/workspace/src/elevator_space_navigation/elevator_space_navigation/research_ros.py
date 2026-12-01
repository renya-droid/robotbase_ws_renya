"""Opt-in research recording; existing state and result interfaces stay intact."""
import hashlib
import math
from pathlib import Path
import time

from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String

from .comparison import StableSelection, comparison_summary
from .trial_record import TrialRecord
from .boarding_admission import AREA_DEFAULTS


class ResearchLink:
    def setup_research(self):
        defaults = dict(comparison_method='legacy', comparison_shadow_geometry='directed_axial_v1',
                        research_distance_enabled=False, experiment_output_dir='',
                        experiment_condition='unspecified', experiment_timeout_sec=0.,
                        selection_confirm_count=1, selection_hold_sec=0.,
                        selection_tolerance_m=.10)
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
            setattr(self, key, self.get_parameter(key).value)
        if self.comparison_method not in ('legacy', 'A', 'B', 'C'):
            raise ValueError('comparison_method must be legacy, A, B or C')
        if not math.isfinite(self.experiment_timeout_sec) or self.experiment_timeout_sec < 0:
            raise ValueError('experiment_timeout_sec must be finite and nonnegative')
        if self.comparison_method != 'legacy' and not (self.use_unknown_shadow and self.use_exit_path_check):
            raise ValueError('comparison requires both legacy predicates enabled; mode controls their application')
        if self.comparison_shadow_geometry not in ('legacy_radial', 'directed_axial_v1'):
            raise ValueError('invalid comparison_shadow_geometry')
        self.distance_pub = self.create_publisher(String, '/elevator_motion_distance', 50)
        self.selection_stability = StableSelection(self.selection_confirm_count,
                                                   self.selection_hold_sec, self.selection_tolerance_m)
        self.research_record = TrialRecord(self.experiment_output_dir) if (
            self.experiment_output_dir or self.comparison_method != 'legacy') else None
        self.decision_pub = self.create_publisher(String, '/elevator_entry_decision', 50)
        self.research_wait_signature = None
        self.research_tick_timer = self.create_timer(.2, self.research_tick,
                                                     callback_group=self.safety_group)

    def research_begin(self):
        recorder = getattr(self, 'research_record', None)
        stability = getattr(self, 'selection_stability', None)
        if stability:
            stability.reset()
        if recorder is None:
            return
        if recorder.current is not None:
            recorder.finish(self.research_ros_time(), self.navigation_unresolved(),
                            forced=('INTERRUPTED', 'RESTART', 'RESTART'))
        config = {p.name: p.value for p in self.get_parameters_by_prefix('').values()}
        for name in ('map_yaml_path',):
            path = Path(getattr(self, name))
            if path.is_file():
                config[name + '_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        # Map pixels are the actual selector input (YAML alone is insufficient).
        if getattr(self, 'map_img', None) is not None:
            config['map_pixels_sha256'] = hashlib.sha256(self.map_img.tobytes()).hexdigest()
        recorder.begin(self.experiment_condition, self.comparison_method, config,
                       self.research_ros_time(), getattr(self, 'waypoint_cycle_id', None))
        self.research_wait_signature = None
        self.research_decision('OBSERVATION_WAIT', ['START_ACCEPTED'])

    def research_ros_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def research_decision(self, decision, reasons, **details):
        recorder = getattr(self, 'research_record', None)
        if recorder is None:
            return
        event = recorder.decision(decision, reasons, self.research_ros_time(), **details)
        if event:
            import json
            self.decision_pub.publish(String(data=json.dumps(event, ensure_ascii=False, allow_nan=False)))

    def research_result(self, text):
        recorder = getattr(self, 'research_record', None)
        if recorder is None or recorder.current is None:
            return
        code = text.split(',', 1)[0]
        reason = getattr(self, 'stop_reason', None) or code
        recorder.result(code, reason)
        if code not in ('GOAL_REACHED', 'MAP_SWITCH_DONE'):
            self.research_decision('DECLINED' if code in ('NG_NO_PATH', 'NG_PATH_REJECTED', 'NG_PATH_CURVED')
                                   else 'ABNORMAL_STOP', [reason, code])

    def research_evaluation(self, obstacles, goal, elapsed):
        if getattr(self, 'research_record', None) is None:
            return
        cells = self.candidate_diagnostics['cells']
        summary = (comparison_summary(cells, self.comparison_method,
                                      {k: getattr(self, k, v) for k, v in AREA_DEFAULTS.items()}) if self.comparison_method != 'legacy'
                   else dict(self.area_stats, gate_reasons=[] if goal else ['LEGACY_SELECTION_REJECTED']))
        self.candidate_diagnostics['comparison'] = summary
        reasons = summary['gate_reasons']
        chosen = None
        if goal is not None:
            chosen = dict(x=goal[0], y=goal[1], yaw=self.goal_footprint_yaw(), score=goal[2],
                          lidar_body_gap_m=min((self.distance_from_obstacle_to_footprint(
                              goal[0], goal[1], self.goal_footprint_yaw(), *p)
                              for p in obstacles), default=None))
        summary['obstacle_point_count'] = len(obstacles)
        self.research_decision('CANDIDATE_AVAILABLE' if goal else 'DECLINED', reasons or ['OK'],
                               metrics=summary, selected=chosen, compute_sec=elapsed, cells=cells)

    def research_tick(self):
        # Runs in the safety group, never performs file I/O or candidate evaluation.
        self._research_tick_locked()

    def _research_tick_locked(self):
        recorder = getattr(self, 'research_record', None)
        if recorder is None or recorder.current is None:
            return
        # The node's lock serializes start/reset/finalization and stop callbacks.
        with self.motion_lock:
            c = recorder.current
            if c is None:
                return
            if getattr(self, 'research_distance_enabled', False) and self.operation_phase in ('ENTERING', 'EXITING'):
                self.research_distance_sample()
            if (self.experiment_timeout_sec and time.monotonic() - c['start'] >= self.experiment_timeout_sec
                    and (c['pending'] is None or c['pending'][0] == 'SUCCESS')):
                last = recorder.latest or {}
                declined = last.get('decision') == 'DECLINED'
                self.request_motion_stop('EXPERIMENT_TIMEOUT')
                if declined:
                    c['pending'] = ('DECLINED', 'DECLINED', last.get('primary_reason', 'NO_VALID_CANDIDATE'))
            if self.operation_phase == 'WAIT_INITIAL_OPEN' and not self.operation_finished:
                health = self.input_health()
                reasons = ['INPUT_FRESHNESS_INVALID'] if not all(v['valid'] for v in health.values()) else []
                door, opened, _, _ = self.get_door_state()
                if not opened:
                    reasons.append({'BLOCKED': 'DOOR_BLOCKED', 'CLOSED': 'DOOR_NOT_OPEN',
                                    'UNKNOWN': 'DOOR_UNKNOWN'}.get(door, 'DOOR_NOT_CONFIRMED_OPEN'))
                if reasons:
                    signature = tuple(reasons)
                    if signature != self.research_wait_signature:
                        self.research_decision('OBSERVATION_WAIT', reasons, input_health=health)
                    self.research_wait_signature = signature
                    self.selection_stability.reset()
                else:
                    self.research_wait_signature = None
            if self.operation_phase in ('CANCEL_TIMEOUT', 'CANCEL_FAILED'):
                recorder.finish(self.research_ros_time(), True, False)
                return
            if self.operation_finished and not self.navigation_unresolved():
                normal = not self.dynamic_costmap_profile or (
                    self.costmap_profile_state == 'normal' and self.costmap_profile_success
                    and self.costmap_profile_request is None)
                success_pending = c['pending'] and c['pending'][0] == 'SUCCESS'
                if not success_pending or (normal and self.exit_map_stage is None):
                    recorder.finish(self.research_ros_time(), False, normal)

    def research_reset(self):
        recorder = getattr(self, 'research_record', None)
        if recorder and recorder.current:
            recorder.finish(self.research_ros_time(), self.navigation_unresolved(),
                            forced=('INTERRUPTED', 'RESET', 'RESET'))
        if getattr(self, 'selection_stability', None):
            self.selection_stability.reset()

    def research_distance_sample(self):
        """Never combine an old scan's map points with the current robot pose.

        Reuse the observation adapter's interpolated scan-time base pose, TF,
        quality gates, freshness limits and finite-return obstacle definition.
        Without this adapter record a missing sample instead of guessing a pose.
        """
        phase = 'entry' if self.operation_phase == 'ENTERING' else 'exit'
        r = self.research_record
        if not self.observation_guard_enabled:
            event = r.measurement(phase, self.research_ros_time(), reason='TIME_SYNC_DISABLED')
        else:
            snap = self.get_observation()
            if 'evidence' not in snap or snap['evidence'].reason != 'OK':
                event = r.measurement(phase, self.research_ros_time(),
                                      reason=snap['detail']['reason'])
            else:
                ev = snap['evidence']
                points = []
                for i, finite in enumerate(ev.finite):
                    if not finite: continue
                    a = ev.origin[2] + float(ev.angles[i]); d = float(ev.ranges[i])
                    x, y = ev.origin[0]+d*math.cos(a), ev.origin[1]+d*math.sin(a)
                    if self.is_inside_elevator(x,y) and not self.is_near_wall_on_static_map(x,y,.15):
                        points.append((x,y))
                pose = [float(v) for v in snap['base_pose']]
                gap = min((self.distance_from_obstacle_to_footprint(*pose,*p) for p in points), default=None)
                event = r.measurement(phase, self.research_ros_time(),
                    stamp=snap['detail']['scan_stamp'], gap=gap, points=len(points),
                    base_pose_at_scan=pose, sensor_pose_at_scan=list(ev.origin),
                    physical_ground_truth=False)
        if event:
            import json
            self.distance_pub.publish(String(data=json.dumps(event, allow_nan=False)))
