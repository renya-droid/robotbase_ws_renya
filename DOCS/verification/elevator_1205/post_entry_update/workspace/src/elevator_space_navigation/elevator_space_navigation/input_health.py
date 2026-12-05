"""Receipt deadlines use steady time; header ages use the ROS clock."""

import math
import threading
import time


class InputHealth:
    def __init__(self, receipt_timeout, stamp_timeout, future_tolerance=0.1,
                 require_stamp=True):
        for value in (receipt_timeout, stamp_timeout):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('input timeouts must be finite and positive')
        if not math.isfinite(future_tolerance) or future_tolerance < 0:
            raise ValueError('future stamp tolerance must be finite and nonnegative')
        self.receipt_timeout = receipt_timeout
        self.stamp_timeout = stamp_timeout
        self.future_tolerance = future_tolerance
        self.require_stamp = require_stamp
        self.received_at = self.stamp = self.progress_at = None
        self.stamp_error = None
        self.lock = threading.Lock()

    def receive(self, msg, now):
        with self.lock:
            self.received_at = now
            stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
            value = None if stamp is None else stamp.sec + stamp.nanosec * 1e-9
            self.stamp_error = None
            if value is not None and (not math.isfinite(value) or value < 0):
                self.stamp_error = 'INVALID_STAMP'
            value = value if value is not None and value > 0 and math.isfinite(value) else None
            if value != self.stamp:
                self.progress_at = now
            self.stamp = value

    def snapshot(self, now, ros_now):
        with self.lock:
            age = None if self.received_at is None else max(0., now - self.received_at)
            stamp_age = None if self.stamp is None else ros_now - self.stamp
            progress_age = None if self.progress_at is None else max(0., now - self.progress_at)
            if age is None:
                state = 'MISSING'
            elif age > self.receipt_timeout:
                state = 'STALE_RECEIPT'
            elif self.stamp_error:
                state = self.stamp_error
            elif self.stamp is None:
                state = 'MISSING_STAMP' if self.require_stamp else 'OK_RECEIPT_ONLY'
            elif stamp_age < -self.future_tolerance:
                state = 'FUTURE_STAMP'
            elif stamp_age > self.stamp_timeout or progress_age > self.stamp_timeout:
                state = 'STALE_STAMP'
            else:
                state = 'OK'
            return {'state': state, 'valid': state in ('OK', 'OK_RECEIPT_ONLY'),
                    'receipt_age_sec': age, 'stamp_age_sec': stamp_age,
                    'stamp_progress_age_sec': progress_age, 'stamp_sec': self.stamp}


class InputHealthMixin:
    def setup_input_health(self):
        defaults = {'scan_timeout_sec': 1.0, 'pose_timeout_sec': 2.0,
                    'scan_stamp_timeout_sec': 1.0, 'pose_stamp_timeout_sec': 2.0,
                    'future_stamp_tolerance_sec': 0.1, 'require_header_stamp': True}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        value = lambda name: self.get_parameter(name).value
        self.input_trackers = {
            name: InputHealth(value(name + '_timeout_sec'), value(name + '_stamp_timeout_sec'),
                              value('future_stamp_tolerance_sec'), value('require_header_stamp'))
            for name in ('scan', 'pose')}

    def record_input(self, name, msg):
        self.input_trackers[name].receive(msg, time.monotonic())

    def input_health(self):
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds / 1e9
        return {name: tracker.snapshot(now, ros_now)
                for name, tracker in self.input_trackers.items()}

    def inputs_valid(self):
        return all(item['valid'] for item in self.input_health().values())
