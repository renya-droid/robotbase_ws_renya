"""Exercise ROS message boundaries without connecting to a running robot."""

import json
import time
from types import SimpleNamespace

from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from elevator_imu_monitor.detector import MotionDetector
from elevator_imu_monitor.node import ElevatorImuMonitor


def monitor():
    messages = []
    obj = SimpleNamespace(
        detector=MotionDetector(), use_orientation=True, axis='z', sign=1.,
        frame_id='', last_received=None, last_valid=None, raw_vertical=None,
        previous_state=None, topic='/imu',
        monitor_id='test-monitor', packet_sequence=0, sample_sequence=0,
        sample_stamp_ros=None, previous_header_stamp=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(time.monotonic()*1e9))),
        state_pub=SimpleNamespace(publish=messages.append),
        get_logger=lambda: SimpleNamespace(info=lambda text: None),
    )
    return obj, messages


def message():
    msg = Imu()
    msg.header.frame_id = 'imu'
    stamp = time.monotonic()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp-int(stamp))*1e9)
    msg.orientation.w = 1.
    msg.linear_acceleration.z = 9.81
    return msg


def test_missing_then_valid_imu_output(monkeypatch):
    obj, messages = monitor()
    monkeypatch.setattr('elevator_imu_monitor.node.time.monotonic', lambda: 10.)
    ElevatorImuMonitor.publish_state(obj)
    assert json.loads(messages[-1].data)['state'] == 'IMU_TIMEOUT'
    for i in range(180):
        monkeypatch.setattr('elevator_imu_monitor.node.time.monotonic', lambda i=i: 10. + i * .02)
        ElevatorImuMonitor.on_imu(obj, message())
    ElevatorImuMonitor.publish_state(obj)
    payload = json.loads(messages[-1].data)
    assert payload['calibrated']
    assert payload['state'] == 'STOPPED_ESTIMATED'
    assert payload['vertical_acceleration_mps2'] == 0.
    assert payload['is_estimate']
    monkeypatch.setattr('elevator_imu_monitor.node.time.monotonic', lambda: 20.)
    ElevatorImuMonitor.publish_state(obj)
    payload = json.loads(messages[-1].data)
    assert payload['state'] == 'IMU_TIMEOUT'
    assert not payload['calibrated']
    assert payload['vertical_acceleration_mps2'] is None


def test_invalid_orientation_and_unavailable_acceleration():
    obj, _ = monitor()
    msg = message()
    msg.orientation_covariance[0] = -1.
    ElevatorImuMonitor.on_imu(obj, msg)
    assert obj.detector.state == 'INVALID_IMU'
    obj.use_orientation = False
    msg = message()
    msg.orientation_covariance[0] = -1.
    ElevatorImuMonitor.on_imu(obj, msg)
    assert obj.detector.state == 'CALIBRATING'
    msg = message()
    msg.linear_acceleration_covariance[0] = -1.
    ElevatorImuMonitor.on_imu(obj, msg)
    assert obj.detector.state == 'INVALID_IMU'


def test_frame_change_and_service_clear_estimate(monkeypatch):
    obj, _ = monitor()
    monkeypatch.setattr('elevator_imu_monitor.node.time.monotonic', lambda: 10.)
    obj.detector.baseline = 9.81
    obj.detector.filtered = 0.
    obj.detector.direction = 'UP'
    obj.frame_id = 'old_imu'
    ElevatorImuMonitor.on_imu(obj, message())
    assert obj.detector.direction is None
    assert obj.detector.baseline is None
    response = ElevatorImuMonitor.recalibrate(obj, Trigger.Request(), Trigger.Response())
    assert response.success
    assert obj.detector.state == 'CALIBRATING'


def test_header_replay_and_future_stamps_invalidate_monitor(monkeypatch):
    monkeypatch.setattr('elevator_imu_monitor.node.time.monotonic', lambda: 10.)
    obj, _ = monitor()
    msg=message();ElevatorImuMonitor.on_imu(obj,msg)
    generation=obj.detector.generation
    ElevatorImuMonitor.on_imu(obj,msg)
    assert obj.detector.state=='INVALID_IMU' and obj.detector.generation>generation
    msg=message();msg.header.stamp.sec=12
    ElevatorImuMonitor.on_imu(obj,msg)
    assert obj.detector.state=='INVALID_IMU'


def test_output_identifies_current_source_sample_and_reset_generation(monkeypatch):
    monkeypatch.setattr('elevator_imu_monitor.node.time.monotonic', lambda: 10.)
    obj,messages=monitor();ElevatorImuMonitor.on_imu(obj,message())
    ElevatorImuMonitor.publish_state(obj);a=json.loads(messages[-1].data)
    ElevatorImuMonitor.publish_state(obj);b=json.loads(messages[-1].data)
    assert b['sequence']>a['sequence'] and b['sample_sequence']==a['sample_sequence']
    assert b['sample_stamp_ros']==a['sample_stamp_ros']==10.
    ElevatorImuMonitor.recalibrate(obj,Trigger.Request(),Trigger.Response())
    ElevatorImuMonitor.publish_state(obj);c=json.loads(messages[-1].data)
    assert c['generation']>a['generation'] and not c['calibrated']
