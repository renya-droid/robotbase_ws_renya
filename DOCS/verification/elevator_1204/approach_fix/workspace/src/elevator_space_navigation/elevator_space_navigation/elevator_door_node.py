import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from .input_health import InputHealthMixin
from .observation_ros import ObservationGuard
from .observation import door_evidence
from .door_plane import observation_plane

from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)


class ElevatorDoorNode(ObservationGuard, InputHealthMixin, Node):
    """Recognize the elevator door state from LiDAR observations."""

    def __init__(self):
        super().__init__('elevator_door_node')
        self.setup_input_health()
        self.setup_observation_guard()

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('pose_topic', '/amcl_pose')
        self.declare_parameter('use_odom_pose', True)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_to_map_x', 0.0)
        self.declare_parameter('odom_to_map_y', 0.0)
        self.declare_parameter('odom_to_map_yaw', 0.0)
        self.declare_parameter('door_state_topic', '/elevator_door_state')

        self.declare_parameter('door_left_x', 44.298343658447266)
        self.declare_parameter('door_left_y', 7.2010178565979)
        self.declare_parameter('door_right_x', 45.20166778564453)
        self.declare_parameter('door_right_y', 7.103000164031982)
        self.declare_parameter('elevator_inside_sign', 1.0)

        self.declare_parameter('door_detection_x_margin', 0.12)
        self.declare_parameter('door_closed_band', 0.15)
        self.declare_parameter('door_inside_plane_offset_m', 0.0)
        self.declare_parameter('door_open_depth', 0.40)
        self.declare_parameter('door_min_observation_beams', 5)
        self.declare_parameter('door_open_ratio', 0.60)
        self.declare_parameter('door_closed_ratio', 0.25)
        self.declare_parameter('door_open_confirm_sec', 1.0)
        self.declare_parameter('door_close_confirm_sec', 1.0)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.pose_topic = self.get_parameter('pose_topic').value
        self.use_odom_pose = self.get_parameter('use_odom_pose').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.odom_to_map_x = self.get_parameter('odom_to_map_x').value
        self.odom_to_map_y = self.get_parameter('odom_to_map_y').value
        self.odom_to_map_yaw = self.get_parameter('odom_to_map_yaw').value
        self.door_state_topic = self.get_parameter('door_state_topic').value
        self.door_left_x = self.get_parameter('door_left_x').value
        self.door_left_y = self.get_parameter('door_left_y').value
        self.door_right_x = self.get_parameter('door_right_x').value
        self.door_right_y = self.get_parameter('door_right_y').value
        self.elevator_inside_sign = self.get_parameter(
            'elevator_inside_sign').value
        self.door_detection_x_margin = self.get_parameter(
            'door_detection_x_margin').value
        self.door_closed_band = self.get_parameter('door_closed_band').value
        self.door_inside_plane_offset_m = self.get_parameter(
            'door_inside_plane_offset_m').value
        self.door_open_depth = self.get_parameter('door_open_depth').value
        self.door_min_observation_beams = self.get_parameter(
            'door_min_observation_beams').value
        self.door_open_ratio = self.get_parameter('door_open_ratio').value
        self.door_closed_ratio = self.get_parameter('door_closed_ratio').value
        self.door_open_confirm_sec = self.get_parameter(
            'door_open_confirm_sec').value
        self.door_close_confirm_sec = self.get_parameter(
            'door_close_confirm_sec').value

        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None
        self.latest_scan = None
        self.door_raw_state = 'UNKNOWN'
        self.door_raw_state_since = None
        self.door_confirmed_open = False
        self.door_confirmed_closed = False
        self.last_logged_state = None
        self.last_status_log_time = 0.0

        self.configure_door_based_frame()
        observation_plane(self, (self.door_center_x, self.door_center_y))

        self.door_state_pub = self.create_publisher(
            String, self.door_state_topic, 10)
        # Gazebo bridgeや実機LiDARはBEST_EFFORTで配信することが多いため、
        # センサ向けQoSで購読してQoS不一致による未受信を防ぐ。
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self.odom_offset_sub = self.create_subscription(
            Pose2D, '/elevator_odom_to_map', self.odom_offset_callback, 10)

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pose_sub = None
        self.odom_sub = None
        if self.use_odom_pose:
            self.odom_sub = self.create_subscription(
                Odometry,
                self.odom_topic,
                self.odom_callback,
                qos_profile_sensor_data,
            )
        else:
            self.pose_sub = self.create_subscription(
                PoseWithCovarianceStamped,
                self.pose_topic,
                self.pose_callback,
                amcl_qos,
            )

        # ROSシミュレーション時刻が停止中でもUNKNOWN heartbeatを出せるよう、
        # ドア認識と確定時間には単調増加するsteady clockを使用する。
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            0.1,
            self.update_door_state,
            clock=self.steady_clock,
        )
        # 起動直後にも1件publishし、Topic接続を確認できるようにする。
        self.update_door_state()
        self.get_logger().info(
            f'エレベータドア認識ノードを開始しました: {self.door_state_topic}'
        )

    def pose_callback(self, msg):
        self.observe_pose(msg)
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_yaw = self.yaw_from_quaternion(msg.pose.pose.orientation)
        self.record_input('pose', msg)

    def odom_callback(self, msg):
        odom_x = msg.pose.pose.position.x
        odom_y = msg.pose.pose.position.y
        cos_yaw = math.cos(self.odom_to_map_yaw)
        sin_yaw = math.sin(self.odom_to_map_yaw)
        self.robot_x = (
            self.odom_to_map_x + cos_yaw * odom_x - sin_yaw * odom_y
        )
        self.robot_y = (
            self.odom_to_map_y + sin_yaw * odom_x + cos_yaw * odom_y
        )
        odom_yaw = self.yaw_from_quaternion(msg.pose.pose.orientation)
        self.robot_yaw = math.atan2(
            math.sin(odom_yaw + self.odom_to_map_yaw),
            math.cos(odom_yaw + self.odom_to_map_yaw),
        )
        self.record_input('pose', msg)

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_offset_callback(self, msg):
        self.odom_to_map_x = msg.x
        self.odom_to_map_y = msg.y
        self.odom_to_map_yaw = msg.theta

    def scan_callback(self, msg):
        self.observe_scan(msg)
        self.latest_scan = msg
        self.record_input('scan', msg)

    def configure_door_based_frame(self):
        self.door_center_x = (self.door_left_x + self.door_right_x) / 2.0
        self.door_center_y = (self.door_left_y + self.door_right_y) / 2.0
        door_dx = self.door_right_x - self.door_left_x
        door_dy = self.door_right_y - self.door_left_y
        self.door_width = math.hypot(door_dx, door_dy)

        if self.door_width <= 0.0:
            self.door_axis_x = 1.0
            self.door_axis_y = 0.0
            self.inside_axis_x = 0.0
            self.inside_axis_y = 1.0
            self.get_logger().error('ドア左右端が同じためドア状態を判定できません')
            return

        self.door_axis_x = door_dx / self.door_width
        self.door_axis_y = door_dy / self.door_width
        sign = -1.0 if self.elevator_inside_sign < 0.0 else 1.0
        self.inside_axis_x = -self.door_axis_y * sign
        self.inside_axis_y = self.door_axis_x * sign

    def world_to_elevator_local(self, x, y):
        dx = x - self.door_center_x
        dy = y - self.door_center_y
        local_x = dx * self.door_axis_x + dy * self.door_axis_y
        local_y = dx * self.inside_axis_x + dy * self.inside_axis_y
        return local_x, local_y

    # This is the original EntryNode algorithm, moved without changing its
    # OPEN/CLOSED/BLOCKED/UNKNOWN classification rules.
    def classify_door_state(self):
        if getattr(self,'observation_guard_enabled',False):
            snapshot=self.get_observation()
            if 'evidence' not in snapshot:
                self.publish_observation(dict(snapshot['detail'],state='UNKNOWN'))
                return 'UNKNOWN',dict(observed=0,open=0,closed=0,blocked=0)
            state,summary,detail=door_evidence(self,snapshot['evidence'],snapshot['base_pose'])
            self.publish_observation(dict(snapshot['detail'],**{k:v for k,v in detail.items() if k not in snapshot['detail']},state=state,door_reason=detail['reason']))
            return state,summary
        summary = {
            'observed': 0,
            'open': 0,
            'closed': 0,
            'blocked': 0,
            'open_ratio': 0.0,
            'closed_ratio': 0.0,
        }
        if self.latest_scan is None:
            return 'UNKNOWN', summary
        if self.robot_x is None or self.robot_y is None or self.robot_yaw is None:
            return 'UNKNOWN', summary
        if self.door_width <= 0.0:
            return 'UNKNOWN', summary

        plane = observation_plane(self, (self.robot_x, self.robot_y))
        if plane is None:
            return 'UNKNOWN', summary
        _, _, plane_offset = plane

        half_opening = self.door_width * 0.5 - self.door_detection_x_margin
        if half_opening <= 0.0:
            return 'UNKNOWN', summary

        robot_local_x, robot_local_y = self.world_to_elevator_local(
            self.robot_x, self.robot_y)
        robot_local_y -= plane_offset
        if abs(robot_local_y) < 0.05:
            return 'UNKNOWN', summary

        beyond_sign = 1.0 if robot_local_y < 0.0 else -1.0
        msg = self.latest_scan
        for i, measured_range in enumerate(msg.ranges):
            if math.isnan(measured_range):
                continue
            scan_angle = msg.angle_min + i * msg.angle_increment
            global_angle = self.robot_yaw + scan_angle
            ray_x = math.cos(global_angle)
            ray_y = math.sin(global_angle)
            ray_local_x = ray_x * self.door_axis_x + ray_y * self.door_axis_y
            ray_local_y = ray_x * self.inside_axis_x + ray_y * self.inside_axis_y
            if abs(ray_local_y) < 1e-6:
                continue
            distance_to_door = -robot_local_y / ray_local_y
            if distance_to_door <= 0.0:
                continue
            intersection_x = robot_local_x + distance_to_door * ray_local_x
            if abs(intersection_x) > half_opening:
                continue

            if math.isinf(measured_range):
                if measured_range < 0.0:
                    continue
                effective_range = msg.range_max
            else:
                if measured_range < msg.range_min or measured_range > msg.range_max:
                    continue
                effective_range = measured_range

            summary['observed'] += 1
            hit_local_y = robot_local_y + effective_range * ray_local_y
            if abs(hit_local_y) <= self.door_closed_band:
                summary['closed'] += 1
            elif hit_local_y * beyond_sign >= self.door_open_depth:
                summary['open'] += 1
            else:
                summary['blocked'] += 1

        observed = summary['observed']
        if observed < max(1, int(self.door_min_observation_beams)):
            return 'UNKNOWN', summary
        summary['open_ratio'] = summary['open'] / observed
        summary['closed_ratio'] = summary['closed'] / observed
        if summary['open_ratio'] >= self.door_open_ratio:
            return 'OPEN', summary
        if summary['closed_ratio'] >= self.door_closed_ratio:
            return 'CLOSED', summary
        return 'BLOCKED', summary

    def update_door_state(self):
        health = self.input_health()
        valid = all(item['valid'] for item in health.values())
        if valid:
            raw_state, summary = self.classify_door_state()
        else:
            raw_state = 'UNKNOWN'
            summary = dict(observed=0, open=0, closed=0, blocked=0)
        now = time.monotonic()
        if raw_state != self.door_raw_state:
            self.door_raw_state = raw_state
            self.door_raw_state_since = now
        if self.door_raw_state_since is None:
            self.door_raw_state_since = now

        self.door_confirmed_open = (
            raw_state == 'OPEN'
            and now - self.door_raw_state_since >= self.door_open_confirm_sec
        )
        self.door_confirmed_closed = (
            raw_state == 'CLOSED'
            and now - self.door_raw_state_since >= self.door_close_confirm_sec
        )

        msg = String()
        msg.data = (
            f'{raw_state},confirmed_open={int(self.door_confirmed_open)},'
            f'confirmed_closed={int(self.door_confirmed_closed)},'
            f'observed={summary["observed"]},open={summary["open"]},'
            f'closed={summary["closed"]},blocked={summary["blocked"]},'
            f'inputs_valid={int(valid)},scan_health={health["scan"]["state"]},'
            f'pose_health={health["pose"]["state"]},'
            f'scan_age={health["scan"]["receipt_age_sec"]},'
            f'pose_age={health["pose"]["receipt_age_sec"]},'
            f'scan_stamp_age={health["scan"]["stamp_age_sec"]},'
            f'pose_stamp_age={health["pose"]["stamp_age_sec"]},'
            f'scan_stamp_ros={health["scan"]["stamp_sec"]},'
            f'pose_stamp_ros={health["pose"]["stamp_sec"]}'
        )
        self.door_state_pub.publish(msg)

        # Topicをechoしなくても認識が動いていることと、入力不足を確認できる。
        if raw_state != self.last_logged_state or now - self.last_status_log_time >= 2.0:
            self.get_logger().info(
                'ドア判定: '
                f'{raw_state}, confirmed_open={int(self.door_confirmed_open)}, '
                f'confirmed_closed={int(self.door_confirmed_closed)}, '
                f'observed={summary["observed"]}, open={summary["open"]}, '
                f'closed={summary["closed"]}, blocked={summary["blocked"]}, '
                f'scan={"受信済み" if self.latest_scan is not None else "未受信"}, '
                f'pose={"受信済み" if self.robot_x is not None else "未受信"}'
                f', scan_health={health["scan"]}, pose_health={health["pose"]}'
            )
            self.last_logged_state = raw_state
            self.last_status_log_time = now


def main(args=None):
    from .observer_lifecycle import run_observer
    run_observer(ElevatorDoorNode, args)


if __name__ == '__main__':
    main()
