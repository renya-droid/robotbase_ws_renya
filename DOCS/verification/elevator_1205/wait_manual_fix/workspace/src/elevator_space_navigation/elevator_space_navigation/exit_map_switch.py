"""Post-exit map handoff, advanced without blocking the ROS executor."""

import math
import time
from pathlib import Path
import yaml

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import ClearEntireCostmap, LoadMap, SetInitialPose
from std_msgs.msg import Bool
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from .arrival_geometry import DOOR_KEYS, load_geometry, transfer_pose
from .map_identity import file_identity, grid_identity
from .motion_watchdog import motion_locked


class ExitMapSwitch:
    def setup_exit_map_switch(self):
        self.declare_parameter('elevator_bank_config', '')
        bank_path = self.get_parameter('elevator_bank_config').value
        defaults = {
            'switch_map_after_exit': False,
            'verify_active_map': False,
            'exit_map_yaml_path': '',
            'exit_map_geometry_file': '',
            # Used only without measured destination door geometry.
            'exit_map_initial_pose': [float('nan')] * 3,
            'exit_map_load_service': '/map_server/load_map',
            'exit_map_initial_pose_service': '/set_initial_pose',
            'exit_map_switch_timeout_sec': 30.0,
            'exit_map_localization_wait_sec': 2.0,
            'exit_map_switch_done_topic': '/elevator_map_switch_done',
            # Shared with the before-exit handoff's TF localization check.
            'motion_base_frame': 'base_footprint',
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            if name == 'exit_map_initial_pose' and bank_path:
                # ROS 2 treats an explicit [] override as an uninitialized
                # parameter. Bank mode binds the destination pose from the
                # selected cabin after exit, so there is no shared pose to read.
                self.exit_map_initial_pose = []
            else:
                setattr(self, name, self.get_parameter(name).value)
        if not isinstance(self.motion_base_frame, str) or not self.motion_base_frame.strip():
            raise ValueError('motion_base_frame must be a nonempty TF frame')
        self.exit_map_geometry = None
        self.exit_map_observation = None
        self.exit_map_wait_reasons = []
        self.exit_map_tf_error = ''
        self.exit_map_pose_stable_since = None
        if self.verify_active_map and not self.switch_map_after_exit:
            self.exit_departure_map_identity = file_identity(self.map_yaml_path)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.exit_map_sub = self.create_subscription(OccupancyGrid, '/map', self.exit_map_callback,
                                                        qos, callback_group=self.input_group)
        if self.switch_map_after_exit:
            if not Path(self.exit_map_yaml_path).is_file():
                raise ValueError('exit_map_yaml_path に切り替え先YAMLを指定してください')
            self.exit_bank_arrivals = {}
            bank_fixed_poses = False
            if bank_path:
                from .elevator_bank import load_bank_arrivals
                elevators = yaml.safe_load(Path(bank_path).read_text())['elevators']
                self.exit_bank_arrivals = load_bank_arrivals(elevators, bank_path, self.exit_map_yaml_path)
                bank_fixed_poses = bool(elevators) and all(
                    len(e.get('parameters', {}).get('exit_map_initial_pose', [])) == 3
                    and all(type(v) in (int, float) and math.isfinite(v)
                            for v in e['parameters']['exit_map_initial_pose'])
                    for e in elevators)
                if not self.exit_bank_arrivals and not bank_fixed_poses:
                    raise ValueError('Each bank cabin needs verified arrival geometry or a finite fixed pose')
            if self.exit_map_geometry_file:
                self.exit_map_geometry = load_geometry(self.exit_map_geometry_file)
                if Path(self.exit_map_geometry['map_yaml_path']).resolve() != Path(self.exit_map_yaml_path).resolve():
                    raise ValueError('exit_map_geometry_file and exit_map_yaml_path must refer to the same map')
                if self.elevator_inside_sign != self.exit_map_geometry['elevator_inside_sign']:
                    raise ValueError('Post-exit door ordering must use the same inside sign')
            elif not self.exit_bank_arrivals and not bank_fixed_poses:
                pose = self.exit_map_initial_pose
                if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
                    raise ValueError('exit_map_initial_pose に切替先の [x, y, yaw(rad)] が必要です')
            if (not math.isfinite(self.exit_map_switch_timeout_sec)
                    or self.exit_map_switch_timeout_sec <= 0
                    or not math.isfinite(self.exit_map_localization_wait_sec)
                    or self.exit_map_localization_wait_sec < 0):
                raise ValueError('マップ切替の待機時間・タイムアウトが不正です')
            if self.use_odom_pose or self.pose_topic != '/amcl_pose':
                raise ValueError('Post-exit map switching requires live AMCL localization')
            self.exit_expected_map_identity = file_identity(self.exit_map_yaml_path)
            self.exit_departure_map_identity = file_identity(self.map_yaml_path)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.exit_map_sub = self.create_subscription(OccupancyGrid, '/map', self.exit_map_callback,
                                                        qos, callback_group=self.input_group)
            self.exit_tf_buffer = Buffer()
            # The handoff checks TF from executor callbacks while map/pose
            # services and safety timers are active. Give TF its own executor
            # so those callbacks cannot starve the transform listener.
            self.exit_tf_listener = TransformListener(
                self.exit_tf_buffer, None, spin_thread=True)
            # Only advance this lightweight, stationary handoff at 10 Hz.
            # The expensive candidate search stays on its existing 1 Hz timer.
            self.exit_map_timer = self.create_timer(.1, self.advance_exit_map_switch,
                callback_group=self.safety_group, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.exit_map_client = self.create_client(LoadMap, self.exit_map_load_service)
        self.exit_pose_client = self.create_client(
            SetInitialPose, self.exit_map_initial_pose_service)
        self.exit_map_done_pub = self.create_publisher(
            Bool, self.exit_map_switch_done_topic, 10)
        self.exit_map_stage = None
        self.exit_map_future = None
        self.exit_map_requires_restart = False
        self.exit_map_switched = False
        self.exit_departure_outside_verified = False

    @motion_locked
    def exit_map_callback(self, msg):
        try:
            observed = grid_identity(msg)
        except ValueError as exc:
            observed = {'error': str(exc)}
        self.exit_map_observation = (time.monotonic(), observed)
        if (getattr(self, 'verify_active_map', False) and not self.switch_map_after_exit
                and observed != self.exit_departure_map_identity
                and self.operation_phase not in ('WAIT_INITIAL_OPEN', 'FINISHED')
                and not self.stop_active):
            self.request_motion_stop('ACTIVE_MAP_CHANGED_OR_MISMATCHED')

    def exit_departure_map_ready(self):
        observation = self.exit_map_observation
        return bool(observation and observation[1] == self.exit_departure_map_identity)

    @motion_locked
    def begin_exit_map_switch(self):
        """Start after whole-body exit and stop, before changing map coordinates."""
        if self.stop_active or getattr(self, 'shutdown_requested', False):
            return
        if getattr(self, 'bank_enabled', False) and (
                self.bank_selected is None or
                (self.exit_bank_arrivals and self.exit_map_geometry_file !=
                 self.exit_bank_arrivals[self.bank_selected]['geometry_file'])):
            self.fail_exit_map_switch('選択号機の到着形状が未確定です')
            return
        self.exit_departure_outside_verified = False
        if getattr(self, 'lift_cycle_enabled', False):
            now, ros = self.lift_times()
            if (self.navigation_unresolved() or self.path_checking or not self.inputs_valid()
                    or self.doorway_region() != 'OUTSIDE' or not self.lift_body_stopped(now, ros)
                    or self.lift_foreign_active_ids):
                self.fail_exit_map_switch('車体全体の降車・停止・Nav2終端が未確認です')
                return
            self.exit_departure_outside_verified = True
        source_pose = tuple(getattr(self, key, None) for key in ('robot_x', 'robot_y', 'robot_yaw'))
        try:
            if self.exit_map_geometry:
                source = {key: getattr(self, key) for key in DOOR_KEYS}
                # Capture the measured pose at the whole-body stop. The exit
                # goal may face either direction, so its yaw is not a pose seed.
                self.exit_map_expected_pose = transfer_pose(source, self.exit_map_geometry,
                    source_pose)
            else:
                self.exit_map_expected_pose = tuple(self.exit_map_initial_pose)
        except Exception as exc:
            self.fail_exit_map_switch('退出位置の座標変換失敗: ' + str(exc))
            return
        self.exit_map_done_pub.publish(Bool(data=False))
        self.exit_map_stage = 'LOAD'
        self.exit_map_future = None
        self.exit_map_started = time.monotonic()
        self.operation_phase = 'SWITCHING_MAP'
        self.operation_finished = False
        self.exit_map_wait_reasons = []
        self.exit_map_tf_error = ''
        self.safety_event('exit_map_begin', target=self.exit_map_yaml_path,
                          source_pose=source_pose, initial_pose=self.exit_map_expected_pose)
        self.clear_candidate_evaluation('POST_EXIT_MAP_SWITCH')
        self.publish_status('退室完了：切り替え先の地図サービスを待っています')
        # Restore the saved weights concurrently, now that the body is outside.
        self.request_costmap_profile('normal')
        self.advance_exit_map_switch()

    def fail_exit_map_switch(self, reason):
        self.safety_event('exit_map_failed', stage=self.exit_map_stage,
                          reasons=self.exit_map_wait_reasons,
                          tf_error=self.exit_map_tf_error, reason=reason)
        self.exit_map_stage = None
        self.request_motion_stop('EXIT_MAP_SWITCH_FAILED ' + reason)
        self.operation_phase = 'MAP_SWITCH_FAILED'
        self.exit_map_done_pub.publish(Bool(data=False))
        self.publish_status(f'マップ切替中止：{reason}')
        self.publish_experiment_result('NG_MAP_SWITCH,0.00,0.00,0.0')

    @motion_locked
    def advance_exit_map_switch(self):
        if self.exit_map_stage is None or self.stop_active or self.operation_finished or getattr(self, 'shutdown_requested', False):
            return
        if getattr(self, 'lift_cycle_enabled', False):
            now, ros = self.lift_times()
            if (self.navigation_unresolved() or self.lift_foreign_active_ids
                    or not self.lift_body_stopped(now, ros)):
                self.fail_exit_map_switch('切替中の車体停止・Nav2終端を確認できません')
                return
        if time.monotonic() - self.exit_map_started >= self.exit_map_switch_timeout_sec:
            details = ','.join(self.exit_map_wait_reasons) or self.exit_map_stage
            self.fail_exit_map_switch(f'地図切替タイムアウト ({details})。地図と自己位置を確認してください')
            return
        try:
            self._advance_exit_map_switch()
        except Exception as exc:
            self.fail_exit_map_switch(str(exc))

    def exit_localization_ready(self):
        """Require fresh target-map AMCL and TF; a service response is not localization."""
        now_ros = self.get_clock().now().nanoseconds / 1e9
        health = self.input_health()
        reasons = []
        for key in ('pose', 'scan'):
            item = health.get(key, {})
            if not item.get('valid') or (item.get('stamp_sec') or 0.) <= self.exit_map_pose_requested_ros:
                reasons.append(key.upper() + '_STALE_OR_BEFORE_INITIAL_POSE')
        pose = (self.robot_x, self.robot_y, self.robot_yaw)
        if (not all(v is not None and math.isfinite(v) for v in pose)
                or getattr(self, 'last_pose_frame', None) != 'map'):
            reasons.append('AMCL_POSE_INVALID')
        else:
            x, y, yaw = self.exit_map_expected_pose
            if math.hypot(pose[0] - x, pose[1] - y) > getattr(self, 'arrival_pose_tolerance_m', .3):
                reasons.append('AMCL_POSITION_OUTSIDE_TOLERANCE')
            if abs(math.atan2(math.sin(pose[2] - yaw), math.cos(pose[2] - yaw))) > getattr(self, 'arrival_yaw_tolerance_rad', .35):
                reasons.append('AMCL_YAW_OUTSIDE_TOLERANCE')
        covariance = getattr(self, 'last_pose_covariance', None)
        if (covariance is None or any(not math.isfinite(v) or v < 0 for v in covariance)
                or max(covariance[:2]) > getattr(self, 'arrival_max_xy_std_m', .5) ** 2
                or covariance[2] > getattr(self, 'arrival_max_yaw_std_rad', .5) ** 2):
            reasons.append('AMCL_UNCERTAIN')
        tf_error = ''
        try:
            tr = self.exit_tf_buffer.lookup_transform('map', self.motion_base_frame, Time())
            stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            if not -.1 <= now_ros - stamp <= .5 or stamp <= self.exit_map_pose_requested_ros:
                reasons.append('TF_STALE_OR_BEFORE_INITIAL_POSE')
            p, q = tr.transform.translation, tr.transform.rotation
            if (not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                    or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) > 1e-3):
                reasons.append('TF_INVALID')
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            if (not all(v is not None and math.isfinite(v) for v in (*pose, p.x, p.y, yaw))
                    or math.hypot(p.x - pose[0], p.y - pose[1]) > .15
                    or abs(math.atan2(math.sin(yaw - pose[2]), math.cos(yaw - pose[2]))) > .2):
                reasons.append('TF_AMCL_DISAGREE')
        except Exception as exc:
            tf_error = f'{type(exc).__name__}: {exc}'
            reasons.append('TF_UNAVAILABLE')
        observation = self.exit_map_observation
        if not observation or observation[1] != self.exit_expected_map_identity:
            reasons.append('TARGET_MAP_NOT_CONFIRMED')
        if reasons != self.exit_map_wait_reasons:
            self.safety_event('exit_map_wait', stage=self.exit_map_stage,
                              reasons=reasons, tf_error=tf_error)
        self.exit_map_tf_error = tf_error
        self.exit_map_wait_reasons = reasons
        return not reasons

    def _advance_exit_map_switch(self):
        stage = self.exit_map_stage
        if stage == 'LOAD':
            if self.exit_map_future is None:
                if not self.exit_map_client.service_is_ready():
                    return
                request = LoadMap.Request()
                request.map_url = str(Path(self.exit_map_yaml_path).resolve())
                # Door/cabin geometry still belongs to the departure map.
                self.exit_map_requires_restart = True
                self.publish_geometry_markers()
                self.exit_map_load_requested_at = time.monotonic()
                self.safety_event('exit_map_load_requested', map_yaml=request.map_url)
                self.exit_map_future = self.exit_map_client.call_async(request)
                return
            if not self.exit_map_future.done():
                return
            response = self.exit_map_future.result()
            if response.result != LoadMap.Response.RESULT_SUCCESS:
                raise RuntimeError(f'地図読み込み失敗 (result={response.result})')
            if grid_identity(response.map) != self.exit_expected_map_identity:
                raise RuntimeError('MAP_SERVICE_CONTENT_MISMATCH')
            observation = self.exit_map_observation
            if (not observation or observation[0] < self.exit_map_load_requested_at
                    or observation[1] != self.exit_expected_map_identity):
                self.exit_map_wait_reasons = ['WAIT_TARGET_MAP_PUBLICATION']
                return
            self.exit_map_switched = True
            self.exit_map_wait_reasons = []
            self.safety_event('exit_map_load_verified', target=self.exit_map_yaml_path)
            self.publish_geometry_markers()
            self.exit_map_future = None
            self.exit_map_stage = 'INITIAL_POSE'
            self.publish_status('地図切替成功：切替先の自己位置を設定します')
        elif stage == 'INITIAL_POSE':
            if self.exit_map_future is None:
                if not self.exit_pose_client.service_is_ready():
                    return
                x, y, yaw = self.exit_map_expected_pose
                pose = PoseWithCovarianceStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.pose.position.x = x
                pose.pose.pose.position.y = y
                pose.pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.pose.orientation.w = math.cos(yaw / 2)
                pose.pose.covariance[0] = pose.pose.covariance[7] = 0.25
                pose.pose.covariance[35] = 0.0685
                request = SetInitialPose.Request()
                request.pose = pose
                self.exit_map_pose_requested_ros = self.get_clock().now().nanoseconds / 1e9
                self.safety_event('exit_initial_pose_requested', pose=self.exit_map_expected_pose)
                self.exit_map_future = self.exit_pose_client.call_async(request)
                return
            if not self.exit_map_future.done():
                return
            self.exit_map_future.result()
            self.exit_map_future = None
            self.exit_map_pose_stable_since = None
            self.exit_map_stage = 'SETTLE'
        elif stage == 'SETTLE':
            if not self.exit_localization_ready():
                self.exit_map_pose_stable_since = None
                return
            if self.exit_map_pose_stable_since is None:
                self.exit_map_pose_stable_since = time.monotonic()
            if time.monotonic() - self.exit_map_pose_stable_since < self.exit_map_localization_wait_sec:
                return
            self.exit_map_stage = 'CLEAR_GLOBAL'
        elif stage in ('CLEAR_GLOBAL', 'CLEAR_LOCAL'):
            client = (self.global_costmap_clear_client if stage == 'CLEAR_GLOBAL'
                      else self.local_costmap_clear_client)
            if self.exit_map_future is None:
                if client.service_is_ready():
                    self.exit_map_future = client.call_async(ClearEntireCostmap.Request())
                return
            if not self.exit_map_future.done():
                return
            self.exit_map_future.result()
            self.exit_map_future = None
            self.exit_map_stage = 'CLEAR_LOCAL' if stage == 'CLEAR_GLOBAL' else 'RESTORE'
        elif stage == 'RESTORE':
            if not self.exit_localization_ready():
                return
            if not self.request_costmap_profile('normal'):
                return
            self.exit_map_stage = None
            self.operation_finished = True
            self.operation_phase = 'FINISHED'
            self.safety_event('exit_map_ready', elapsed_sec=time.monotonic()-self.exit_map_started,
                              target=self.exit_map_yaml_path)
            self.exit_map_done_pub.publish(Bool(data=True))
            self.publish_status('一連動作完了：退室・地図切替・自己位置設定・コストマップ消去が完了しました')
            self.publish_experiment_result('MAP_SWITCH_DONE,0.00,0.00,0.0')
