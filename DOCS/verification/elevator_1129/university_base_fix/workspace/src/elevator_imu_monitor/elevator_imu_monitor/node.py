"""Observe one IMU topic. Never send robot or elevator commands."""

import json
import math
import time
import uuid
import signal
from dataclasses import fields,asdict

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .detector import MotionDetector, Settings, vertical_acceleration


LABELS = {
    'CALIBRATING': '静止基準を計測中',
    'STOPPED_ESTIMATED': '停止推定（等速移動との区別不可）',
    'IMU_TIMEOUT': 'IMU受信なし',
    'INVALID_IMU': 'IMUデータ無効',
    'UNKNOWN': '昇降状態不明',
}
for direction, label in (('UP', '上昇'), ('DOWN', '下降')):
    for phase, phase_label in (('ACCELERATING', '加速中'), ('CRUISING', '等速区間'), ('BRAKING', '減速中')):
        LABELS[f'{direction}_{phase}_ESTIMATED'] = f'{label}・{phase_label}（推定）'


class ElevatorImuMonitor(Node):
    def __init__(self):
        super().__init__('elevator_imu_monitor')
        for field in fields(Settings):
            self.declare_parameter(field.name, field.default)
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('use_orientation', True)
        self.declare_parameter('vertical_axis', 'z')
        self.declare_parameter('vertical_sign', 1.0)
        self.declare_parameter('publish_period_seconds', 0.5)
        value = lambda name: self.get_parameter(name).value
        self.detector = MotionDetector(Settings(**{f.name: value(f.name) for f in fields(Settings)}))
        self.topic = value('imu_topic')
        self.use_orientation = value('use_orientation')
        self.axis, self.sign = value('vertical_axis'), value('vertical_sign')
        vertical_acceleration((0., 0., 0.), axis=self.axis, sign=self.sign)
        period = value('publish_period_seconds')
        if not math.isfinite(period) or period <= 0:
            raise ValueError('publish_period_seconds must be finite and positive')
        self.frame_id = ''
        self.monitor_id = uuid.uuid4().hex
        self.packet_sequence = 0
        self.sample_sequence = 0
        self.sample_stamp_ros = None
        self.previous_header_stamp = None
        self.last_received = None
        self.last_valid = None
        self.raw_vertical = None
        self.previous_state = None
        self.state_pub = self.create_publisher(String, '~/state', 10)
        self.subscription = self.create_subscription(Imu, self.topic, self.on_imu, qos_profile_sensor_data)
        self.reset_service = self.create_service(Trigger, '~/recalibrate', self.recalibrate)
        self.timer = self.create_timer(period, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'独立IMU監視を開始: {self.topic} / 停止した状態で基準計測してください')

    def on_imu(self, msg):
        now = time.monotonic()
        self.last_received = now
        try:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            ros_now = self.get_clock().now().nanoseconds / 1e9
            if (stamp <= 0 or ros_now - stamp > self.detector.settings.imu_timeout_seconds
                    or stamp > ros_now + .1
                    or (self.previous_header_stamp is not None and stamp <= self.previous_header_stamp)):
                raise ValueError('IMUサンプル時刻が欠落・停滞・逆転、または鮮度範囲外です')
            self.previous_header_stamp = stamp
            if msg.linear_acceleration_covariance[0] < 0:
                raise ValueError('IMUに加速度データがありません')
            quaternion = None
            if self.use_orientation:
                if msg.orientation_covariance[0] < 0:
                    raise ValueError('IMUに姿勢データがありません。固定軸を使う場合は use_orientation:=false')
                q = msg.orientation
                quaternion = (q.x, q.y, q.z, q.w)
            if self.frame_id and msg.header.frame_id != self.frame_id:
                self.detector.reset()
            self.frame_id = msg.header.frame_id
            a, g = msg.linear_acceleration, msg.angular_velocity
            vertical = vertical_acceleration((a.x, a.y, a.z), quaternion, self.axis, self.sign)
            if not math.isfinite(vertical):
                raise ValueError('鉛直加速度の計算結果が無効です')
            gyro = math.sqrt(g.x * g.x + g.y * g.y + g.z * g.z)
            if msg.angular_velocity_covariance[0] < 0 or not math.isfinite(gyro):
                raise ValueError('基準計測の静止判定に必要な角速度データがありません')
        except ValueError as error:
            self.detector.reset('INVALID_IMU', str(error))
            self.raw_vertical = None
            return
        self.raw_vertical = vertical
        self.last_valid = now
        self.sample_sequence += 1
        self.sample_stamp_ros = stamp
        self.detector.update(now, vertical, gyro)

    def recalibrate(self, request, response):
        self.detector.reset()
        self.raw_vertical = None
        response.success = True
        response.message = '基準計測をリセットしました。エレベータとロボットを停止させてください。'
        return response

    def publish_state(self):
        now = time.monotonic()
        self.detector.check_timeout(now)
        d = self.detector
        state = d.state
        if self.last_received is None or now - self.last_received > d.settings.imu_timeout_seconds:
            state = 'IMU_TIMEOUT'
        payload = {
            'schema': 1,
            'monitor_id': self.monitor_id,
            'generation': d.generation,
            'sequence': self.packet_sequence,
            'sample_sequence': self.sample_sequence,
            'sample_stamp_ros': self.sample_stamp_ros,
            'state': state,
            'label': LABELS[state],
            'reason': 'IMUの受信を待っています' if state == 'IMU_TIMEOUT' else d.reason,
            'imu_topic': self.topic,
            'frame_id': self.frame_id,
            'calibrated': d.baseline is not None,
            'baseline_mps2': d.baseline,
            'raw_vertical_mps2': self.raw_vertical if d.last_sample is not None else None,
            'vertical_acceleration_mps2': d.filtered,
            'estimated_direction': d.direction,
            'sample_age_seconds': None if self.last_valid is None else round(now - self.last_valid, 3),
            'is_estimate': True,
            'detector': {'pulse': d.pulse, 'candidate': d.candidate, 'braking': d.braking,
                         'trip_elapsed_sec': None if d.trip_start is None else now-d.trip_start,
                         'quiet_elapsed_sec': None if d.quiet_start is None else now-d.quiet_start},
            'thresholds': asdict(d.settings),
        }
        self.packet_sequence += 1
        self.state_pub.publish(String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))
        if state != self.previous_state:
            self.get_logger().info(f'{LABELS[state]} / {payload["reason"]}')
            self.previous_state = state


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopped=False
    def stop(_signum, _frame):
        nonlocal stopped
        stopped=True
    previous={s:signal.signal(s,stop) for s in (signal.SIGINT,signal.SIGTERM)}
    node=executor=None
    try:
        node = ElevatorImuMonitor()
        executor=SingleThreadedExecutor();executor.add_node(node)
        while rclpy.ok() and not stopped:executor.spin_once(timeout_sec=.1)
    finally:
        if executor is not None:executor.shutdown()
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        for s,handler in previous.items():signal.signal(s,handler)
