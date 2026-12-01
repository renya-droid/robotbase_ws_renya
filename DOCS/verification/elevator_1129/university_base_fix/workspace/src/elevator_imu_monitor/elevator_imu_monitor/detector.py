"""Pure signal processing; no ROS and no robot control."""

import math
from dataclasses import dataclass
from statistics import pstdev


@dataclass(frozen=True)
class Settings:
    calibration_seconds: float = 3.0
    calibration_min_samples: int = 30
    calibration_max_stddev: float = 0.15
    calibration_max_gyro: float = 0.10
    filter_time_constant: float = 0.20
    acceleration_threshold: float = 0.25
    release_threshold: float = 0.12
    confirmation_seconds: float = 0.25
    stop_confirmation_seconds: float = 1.0
    imu_timeout_seconds: float = 1.0
    max_trip_seconds: float = 90.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        if self.calibration_min_samples < 2 or int(self.calibration_min_samples) != self.calibration_min_samples:
            raise ValueError('calibration_min_samples must be an integer >= 2')
        if self.release_threshold >= self.acceleration_threshold:
            raise ValueError('release_threshold must be below acceleration_threshold')


def vertical_acceleration(acceleration, quaternion=None, axis='z', sign=1.0):
    """Project specific force into ENU world Z, or a configured fixed axis."""
    if not all(math.isfinite(value) for value in acceleration):
        raise ValueError('加速度が有限値ではありません')
    if quaternion is None:
        if axis not in ('x', 'y', 'z') or sign not in (-1., 1.):
            raise ValueError('vertical_axis は x/y/z、vertical_sign は +1/-1 が必要です')
        return acceleration['xyz'.index(axis)] * sign
    if not all(math.isfinite(value) for value in quaternion):
        raise ValueError('姿勢が有限値ではありません')
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1e-6:
        raise ValueError('IMU姿勢のクォータニオンが無効です')
    x, y, z, w = (value / norm for value in quaternion)
    ax, ay, az = acceleration
    return 2 * (x * z - w * y) * ax + 2 * (y * z + w * x) * ay + (1 - 2 * (x * x + y * y)) * az


class MotionDetector:
    def __init__(self, settings=None):
        self.settings = settings or Settings()
        self.reset()

    def reset(self, state='CALIBRATING', reason='静止状態で基準値を計測してください'):
        self.generation = getattr(self, 'generation', 0) + 1
        self.state = state
        self.reason = reason
        self.baseline = None
        self.filtered = None
        self.last_sample = None
        self.samples = []
        self.calibration_start = None
        self.direction = None
        self.trip_start = None
        self.braking = False
        self.quiet_start = None
        self.pulse = 0
        self.candidate = 0
        self.candidate_start = None

    def check_timeout(self, now):
        if self.last_sample is not None and now - self.last_sample > self.settings.imu_timeout_seconds:
            self.reset('IMU_TIMEOUT', 'IMU受信が途絶えました。再受信後に静止基準を再計測します')
        return self.state

    def update(self, now, vertical, gyro_norm=0.0):
        if not all(math.isfinite(v) for v in (now, vertical, gyro_norm)):
            self.reset('INVALID_IMU', 'IMUに有限値でないデータがあります')
            return self.state
        self.check_timeout(now)
        previous = self.last_sample
        if previous is not None and now <= previous:
            self.reset('INVALID_IMU', 'サンプル時刻が逆転・重複しました')
            return self.state
        self.last_sample = now
        s = self.settings
        if self.baseline is None:
            self.state = 'CALIBRATING'
            if gyro_norm > s.calibration_max_gyro:
                self.samples.clear()
                self.calibration_start = None
                self.reason = '回転を検出したため基準計測をやり直します'
                return self.state
            if self.calibration_start is None:
                self.calibration_start = now
            self.samples.append(vertical)
            # Keep memory bounded even with unexpectedly high sample rates.
            if len(self.samples) > 10000:
                self.samples = self.samples[::2]
            if now - self.calibration_start >= s.calibration_seconds and len(self.samples) >= s.calibration_min_samples:
                if pstdev(self.samples) > s.calibration_max_stddev:
                    self.samples.clear()
                    self.calibration_start = None
                    self.reason = '加速度が不安定です。停止した状態で再計測します'
                else:
                    self.baseline = sum(self.samples) / len(self.samples)
                    self.filtered = 0.0
                    self.samples.clear()
                    self.state = 'STOPPED_ESTIMATED'
                    self.reason = '静止中に基準計測したという前提で停止と推定'
            return self.state

        dt = now - previous
        alpha = 1.0 - math.exp(-dt / s.filter_time_constant)
        self.filtered += alpha * (vertical - self.baseline - self.filtered)
        if self.trip_start is not None and now - self.trip_start > s.max_trip_seconds:
            self.state = 'UNKNOWN'
            self.reason = '推定時間の上限を超えました。停止を確認して再基準計測してください'
            return self.state
        if self.state == 'UNKNOWN':
            return self.state

        # Hysteresis plus a sustained pulse prevents single-sample vibration
        # from immediately being treated as an elevator start or brake.
        desired = (1 if self.filtered >= s.acceleration_threshold else
                   -1 if self.filtered <= -s.acceleration_threshold else
                   0 if abs(self.filtered) <= s.release_threshold else self.pulse)
        if desired != self.candidate:
            self.candidate, self.candidate_start = desired, now
        elif self.candidate_start is not None and now - self.candidate_start >= s.confirmation_seconds:
            self.pulse = desired

        if self.direction is None and self.pulse:
            self.direction = 'UP' if self.pulse > 0 else 'DOWN'
            self.trip_start = now
        if self.direction is None:
            self.state = 'STOPPED_ESTIMATED'
            self.reason = '有意な鉛直加速度なし。等速移動との区別はできません'
            return self.state

        direction_sign = 1 if self.direction == 'UP' else -1
        if self.pulse == -direction_sign:
            self.braking = True
            self.quiet_start = None
        elif self.pulse == direction_sign:
            self.braking = False
            self.quiet_start = None

        if self.braking and self.pulse == 0 and abs(self.filtered) <= s.release_threshold:
            if self.quiet_start is None:
                self.quiet_start = now
            if now - self.quiet_start >= s.stop_confirmation_seconds:
                self.direction = None
                self.trip_start = None
                self.braking = False
                self.quiet_start = None
                self.state = 'STOPPED_ESTIMATED'
                self.reason = '逆向き加速度の後に安定したため停止と推定（確定ではありません）'
                return self.state
        elif self.pulse != 0 or abs(self.filtered) > s.release_threshold:
            self.quiet_start = None

        phase = 'BRAKING' if self.braking else 'ACCELERATING' if self.pulse == direction_sign else 'CRUISING'
        self.state = f'{self.direction}_{phase}_ESTIMATED'
        self.reason = '最初の加速度を発進、逆向きの加速度を減速と仮定した推定'
        return self.state
