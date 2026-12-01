import math

import pytest

from elevator_imu_monitor.detector import MotionDetector, Settings, vertical_acceleration


class Stream:
    def __init__(self):
        self.detector = MotionDetector()
        self.now = 0.0

    def feed(self, acceleration, seconds, gyro=0.0):
        for _ in range(round(seconds * 50)):
            self.now += .02
            self.detector.update(self.now, 9.81 + acceleration, gyro)
        return self.detector.state


@pytest.mark.parametrize('sign, direction', [(1, 'UP'), (-1, 'DOWN')])
def test_complete_trip(sign, direction):
    stream = Stream()
    assert stream.feed(0, 3.5) == 'STOPPED_ESTIMATED'
    assert stream.feed(sign * .7, 1.5) == f'{direction}_ACCELERATING_ESTIMATED'
    assert stream.feed(0, 3) == f'{direction}_CRUISING_ESTIMATED'
    assert stream.feed(-sign * .7, 1.5) == f'{direction}_BRAKING_ESTIMATED'
    assert stream.feed(0, 3) == 'STOPPED_ESTIMATED'
    assert stream.detector.direction is None


def test_spike_and_quiet_noise_do_not_start_trip():
    stream = Stream()
    stream.feed(0, 3.5)
    stream.feed(2, .02)
    assert stream.feed(0, 2) == 'STOPPED_ESTIMATED'
    for _ in range(50):
        stream.feed(.08, .02)
        stream.feed(-.08, .02)
    assert stream.detector.direction is None


def test_calibration_needs_enough_samples_and_low_variance():
    d = MotionDetector()
    d.update(0, 9.81)
    d.update(4, 9.81)
    assert d.baseline is None  # Gap restarts calibration; elapsed time alone is insufficient.
    stream = Stream()
    for i in range(200):
        stream.feed(1 if i % 2 else -1, .02)
    assert stream.detector.baseline is None
    assert stream.feed(0, 7) == 'STOPPED_ESTIMATED'


def test_rotation_resets_calibration_window():
    stream = Stream()
    stream.feed(0, 2)
    stream.feed(0, .1, gyro=.5)
    assert stream.feed(0, 2) == 'CALIBRATING'
    assert stream.feed(0, 2) == 'STOPPED_ESTIMATED'


def test_timeout_discards_direction_and_baseline():
    stream = Stream()
    stream.feed(0, 3.5)
    stream.feed(.7, 2)
    assert stream.detector.check_timeout(stream.now + 1.1) == 'IMU_TIMEOUT'
    assert stream.detector.baseline is None
    assert stream.detector.direction is None
    stream.now += 1.1
    assert stream.feed(0, 1) == 'CALIBRATING'


def test_trip_timeout_requires_manual_recalibration():
    stream = Stream()
    stream.feed(0, 3.5)
    stream.feed(.7, 1.5)
    assert stream.feed(0, 91) == 'UNKNOWN'
    assert stream.feed(-.7, 2) == 'UNKNOWN'
    stream.detector.reset()
    assert stream.feed(0, 3.5) == 'STOPPED_ESTIMATED'


def test_orientation_projection_and_fixed_axis():
    # 90 degrees about X: sensor Y is world vertical.
    q = (math.sqrt(.5), 0, 0, math.sqrt(.5))
    assert vertical_acceleration((0, 10.5, 0), q) == pytest.approx(10.5)
    assert vertical_acceleration((0, 0, -10.5), axis='z', sign=-1.) == 10.5
    with pytest.raises(ValueError):
        vertical_acceleration((0, 0, 9.81), (0, 0, 0, 0))
    with pytest.raises(ValueError):
        vertical_acceleration((0, float('nan'), 9.81))


def test_invalid_sample_discards_previous_estimate():
    stream = Stream()
    stream.feed(0, 3.5)
    assert stream.detector.update(stream.now + .02, float('nan')) == 'INVALID_IMU'
    assert stream.detector.baseline is None


@pytest.mark.parametrize('values', [
    {'release_threshold': .3}, {'filter_time_constant': 0},
    {'acceleration_threshold': float('nan')}, {'calibration_min_samples': 1},
])
def test_invalid_settings(values):
    with pytest.raises(ValueError):
        Settings(**values)
