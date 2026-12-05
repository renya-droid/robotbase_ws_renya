"""Correlated trial/decision records. Disk I/O runs off the control callbacks."""
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import queue
import statistics
import threading
import time
from uuid import uuid4
from .motion_distance import MotionDistance



def config_value(value):
    """Preserve optional ROS NaN/Inf parameters explicitly, never as measurements."""
    if isinstance(value, float) and not math.isfinite(value):
        return {'nonfinite_parameter': str(value)}
    if isinstance(value, dict):
        return {k: config_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, bytes, bytearray)) or type(value).__module__ == 'array':
        return [config_value(v) for v in value]
    return value


def utc():
    return datetime.now(timezone.utc).isoformat()


def outcome(code, reason=''):
    if code in ('GOAL_REACHED', 'MAP_SWITCH_DONE'):
        return 'SUCCESS'
    if 'TIMEOUT' in code or 'TIMEOUT' in reason:
        return 'TIMEOUT'
    if code == 'NG_MANUAL_STOP' or reason in ('SHUTDOWN', 'RESET'):
        return 'INTERRUPTED'
    if any(s in reason for s in ('INPUT_', 'STALE', 'IMU_', 'WATCHDOG_DELAY', 'SOURCE_CHANGED')):
        return 'INPUT_FAULT'
    if 'NAV' in code or 'PLANNER' in reason or code == 'NG_MAP_SWITCH':
        return 'NAV2_FAILURE' if code != 'NG_MAP_SWITCH' else 'MAP_SWITCH_FAILURE'
    if code in ('NG_NO_PATH', 'NG_PATH_REJECTED', 'NG_PATH_CURVED', 'DECLINED'):
        return 'DECLINED'
    return 'ABNORMAL_STOP'


class TrialRecord:
    FIELDS = ('trial_id', 'condition', 'method', 'config_sha256', 'config_json',
              'start_utc', 'end_utc', 'start_ros_sec', 'end_ros_sec', 'duration_sec',
              'outcome', 'result_code', 'result_reason', 'completion_scope', 'decision', 'primary_reason', 'reasons_json',
              'candidate_count', 'obstacle_point_count', 'shadow_rate_pct',
              'selected_x', 'selected_y', 'selected_yaw', 'selected_score', 'lidar_body_gap_m',
              'metrics_json', 'selected_json', 'decision_compute_sec',
              'entry_duration_sec', 'exit_duration_sec', 'stability_wait_sec',
              'nav_unresolved', 'normal_profile_ready', 'physical_stop_verified',
              'logging_error', 'attempt_denominator', 'boarding_denominator', 'motion_distance_json', 'decision_timings_json')

    def __init__(self, directory='', clock=time.monotonic):
        self.clock = clock
        self.lock = threading.RLock()
        self.current = None
        self.latest = None
        self.error = None
        self.rows = []  # In-memory summaries also support deterministic tests.
        self.q = queue.Queue(maxsize=512)
        self.directory = None
        self.worker = None
        if directory:
            self.directory = Path(directory).expanduser() / ('run_' + uuid4().hex)
            self.directory.mkdir(parents=True, exist_ok=False)
            self.worker = threading.Thread(target=self._write, daemon=True)
            self.worker.start()

    def _write(self):
        try:
            with (self.directory / 'decisions.jsonl').open('w', encoding='utf8') as history, \
                    (self.directory / 'trials.csv').open('w', newline='', encoding='utf8') as summary:
                writer = csv.DictWriter(summary, fieldnames=self.FIELDS)
                writer.writeheader()
                summary.flush()
                while True:
                    item = self.q.get()
                    if item is None:
                        break
                    kind, payload = item
                    if kind == 'decision':
                        history.write(json.dumps(payload, ensure_ascii=False, allow_nan=False) + '\n')
                        history.flush()
                    else:
                        writer.writerow(payload)
                        summary.flush()
        except Exception as exc:
            self.error = str(exc)

    def _enqueue(self, kind, payload):
        if self.worker:
            try:
                self.q.put_nowait((kind, payload))
            except queue.Full:
                self.error = 'record_queue_full'

    def begin(self, condition, method, config, ros_time, correlation=None):
        with self.lock:
            if self.current is not None:
                raise RuntimeError('previous trial must be finalized before beginning')
            config_json = json.dumps(config_value(config), sort_keys=True, ensure_ascii=False, allow_nan=False)
            self.current = dict(trial_id=uuid4().hex, condition=condition, method=method,
                                config_json=config_json,
                                config_sha256=hashlib.sha256(config_json.encode()).hexdigest(),
                                start_utc=utc(), start_ros_sec=ros_time, start=self.clock(),
                                phases={}, durations={}, pending=None, correlation=correlation,
                                selected=None, metrics=None, compute=None, stability_wait=0.,
                                entered=False, sequence=0, motion_distance=MotionDistance(), evaluation_timings=[],
                                scope='map_switch_cycle' if config.get('switch_map_after_exit') else
                                      'full_door_cycle' if config.get('use_full_door_cycle') else 'entry_only')
            self.latest = None
            return self.current['trial_id']

    def decision(self, decision, reasons, ros_time, **detail):
        with self.lock:
            if self.current is None:
                return None
            c = self.current
            c['sequence'] += 1
            reasons = list(dict.fromkeys(reasons))
            event = dict(schema=1, trial_id=c['trial_id'], sequence=c['sequence'],
                         condition=c['condition'], method=c['method'],
                         config_sha256=c['config_sha256'], correlation=c['correlation'],
                         utc=utc(), ros_time=ros_time, steady_time_sec=self.clock(),
                         decision=decision, primary_reason=reasons[0] if reasons else 'OK',
                         reasons=reasons, **detail)
            for source, dest in (('selected', 'selected'), ('metrics', 'metrics'),
                                 ('compute_sec', 'compute'), ('stability_wait_sec', 'stability_wait')):
                if source in detail:
                    c[dest] = detail[source]
            if 'compute_sec' in detail:
                c['evaluation_timings'].append(dict(compute_sec=detail['compute_sec'],
                    candidate_count=(detail.get('metrics') or {}).get('total_count'),
                    obstacle_point_count=(detail.get('metrics') or {}).get('obstacle_point_count')))
            self.latest = event
            self._enqueue('decision', event)
            return event

    def measurement(self, phase, ros_time, stamp=None, gap=None, reason='OK', points=0, **detail):
        with self.lock:
            if self.current is None:
                return None
            status = self.current['motion_distance'].sample(phase, stamp, gap, reason, points)
            if status == 'DUPLICATE':
                return None
            last = self.latest
            event = self.decision('DISTANCE_SAMPLE', [status, reason], ros_time,
                record_kind='motion_distance', phase=phase, scan_stamp=stamp,
                observed_body_gap_m=gap, obstacle_points=points, **detail)
            self.latest = last  # Measurement does not replace the admission decision.
            return event

    def phase(self, name, entering):
        with self.lock:
            if self.current is None:
                return
            c = self.current
            if entering:
                c['phases'].setdefault(name, self.clock())
                if name == 'entry':
                    c['entered'] = True
            elif name in c['phases']:
                c['durations'].setdefault(name, self.clock() - c['phases'][name])

    def result(self, code, reason=''):
        with self.lock:
            if self.current is not None:
                pending = self.current['pending']
                # Failure overrides preliminary GOAL_REACHED before map/profile completion.
                if pending is None or pending[0] == 'SUCCESS':
                    self.current['pending'] = (outcome(code, reason), code, reason)

    def finish(self, ros_time, nav_unresolved=False, normal_profile_ready=False,
               forced=None):
        with self.lock:
            if self.current is None:
                return None
            c = self.current
            status, code, reason = forced or c['pending'] or ('INTERRUPTED', 'UNFINISHED', '')
            last = self.latest or {}
            metrics, selected = c['metrics'] or {}, c['selected'] or {}
            row = dict(trial_id=c['trial_id'], condition=c['condition'], method=c['method'],
                       config_sha256=c['config_sha256'], config_json=c['config_json'],
                       start_utc=c['start_utc'], end_utc=utc(), start_ros_sec=c['start_ros_sec'],
                       end_ros_sec=ros_time, duration_sec=self.clock() - c['start'],
                       outcome=status, result_code=code, result_reason=reason, completion_scope=c['scope'],
                       candidate_count=metrics.get('valid_count', metrics.get('free_count')),
                       obstacle_point_count=metrics.get('obstacle_point_count'),
                       shadow_rate_pct=metrics.get('shadow_rate_pct'),
                       selected_x=selected.get('x'), selected_y=selected.get('y'),
                       selected_yaw=selected.get('yaw'), selected_score=selected.get('score'),
                       lidar_body_gap_m=selected.get('lidar_body_gap_m'), decision=last.get('decision'),
                       primary_reason=last.get('primary_reason') or reason,
                       reasons_json=json.dumps(last.get('reasons', [])),
                       metrics_json=json.dumps(c['metrics']), selected_json=json.dumps(c['selected']),
                       decision_compute_sec=c['compute'], entry_duration_sec=c['durations'].get('entry'),
                       exit_duration_sec=c['durations'].get('exit'), stability_wait_sec=c['stability_wait'],
                       nav_unresolved=nav_unresolved, normal_profile_ready=normal_profile_ready,
                       physical_stop_verified=False, logging_error=self.error,
                       attempt_denominator=1, boarding_denominator=int(c['entered']),
                       motion_distance_json=json.dumps(c['motion_distance'].summary()),
                       decision_timings_json=json.dumps(c['evaluation_timings']))
            self.rows.append(row)
            self._enqueue('summary', row)
            self.current = None
            return row

    def close(self):
        if self.worker:
            try:
                self.q.put(None, timeout=1.)
                self.worker.join(timeout=2.)
                if self.worker.is_alive():
                    self.error = 'record_flush_timeout'
            except queue.Full:
                self.error = 'record_flush_queue_full'
