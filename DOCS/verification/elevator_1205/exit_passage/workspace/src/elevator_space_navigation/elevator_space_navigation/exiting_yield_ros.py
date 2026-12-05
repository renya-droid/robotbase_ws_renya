"""Optional, outside-only courtesy backup using the existing Nav2 stop owner."""
import math
import numpy as np

from action_msgs.msg import GoalStatusArray
from nav2_msgs.action import BackUp, DriveOnHeading
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from rcl_interfaces.srv import GetParameters
from tf2_ros import Buffer, TransformListener

from .exiting_yield import (DEFAULTS, DoorApproach, validate_yield_settings,
                           reverse_samples, reverse_observed_free, straight_samples, straight_observed_free)
from .motion_watchdog import motion_locked
from .observation import ScanEvidence
from .yield_odometry import YieldOdometry


class ExitingYieldLink:
    def setup_exiting_yield(self):
        for key, default in DEFAULTS.items():
            self.declare_parameter(key, default)
            setattr(self, key, self.get_parameter(key).value)
        settings = {k: getattr(self, k) for k in DEFAULTS}
        settings.update({k: getattr(self, k) for k in ('stop_latching_enabled', 'lift_cycle_enabled',
                                                      'use_door_based_elevator', 'use_exiting_person_wait',
                                                      'sweep_monitor_enabled')})
        validate_yield_settings(settings)
        self.exiting_approach = DoorApproach(self.exiting_yield_min_points,
            self.exiting_yield_approach_m, self.exiting_yield_confirm_sec,
            self.exiting_yield_scan_max_age_sec)
        self.exiting_yield_odometry = YieldOdometry()
        self.reset_exiting_yield()
        self.exiting_foreign_backup_ids = set()
        self.exiting_foreign_return_ids = set()
        self.exiting_behavior_frame = None
        self.exiting_return_behavior_verified = False
        self.exiting_behavior_future = None
        self.exiting_behavior_requested_at = None
        if not self.exiting_yield_enabled:
            return
        self.exiting_yield_tf = Buffer()
        self.exiting_yield_listener = TransformListener(self.exiting_yield_tf, self)
        self.exiting_backup_client = ActionClient(self, BackUp, '/backup', callback_group=self.safety_group)
        if self.exiting_yield_return_to_wait:
            self.exiting_return_client = ActionClient(self, DriveOnHeading, '/drive_on_heading',
                                                      callback_group=self.safety_group)
        self.exiting_behavior_client = self.create_client(GetParameters,
            '/behavior_server/get_parameters', callback_group=self.safety_group)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.exiting_backup_status_sub = self.create_subscription(GoalStatusArray,
            '/backup/_action/status', self.exiting_backup_status, qos, callback_group=self.safety_group)
        if self.exiting_yield_return_to_wait:
            self.exiting_return_status_sub = self.create_subscription(GoalStatusArray,
                '/drive_on_heading/_action/status', self.exiting_return_status, qos,
                callback_group=self.safety_group)

    def reset_exiting_yield(self):
        self.exiting_yield_stage = 'IDLE'
        self.exiting_yield_ready = self.exiting_yield_used = False
        self.exiting_yield_open_at = self.exiting_yield_started = self.exiting_yield_clear_since = None
        self.exiting_yield_reason = 'WAIT_NEW_STATIONARY_SCAN'
        self.exiting_yield_wait_pose = self.exiting_yield_wait_geometry = None
        self.exiting_yield_backed = False
        self.exiting_yield_returned = False
        self.exiting_yield_body_pose = None
        self.exiting_approach.reset()

    def exiting_yield_admission_ready(self):
        if not self.exiting_yield_enabled:
            return True
        now, ros_now = self.lift_times()
        health = self.input_health()
        return (self.exiting_yield_stage == 'IDLE' and self.exiting_yield_ready
                and not ((self.exiting_foreign_backup_ids | self.exiting_foreign_return_ids) - {self.nav_goal_uuid})
                and self.lift_body_stopped(now, ros_now) and self.inputs_valid()
                and health['scan']['receipt_age_sec'] <= self.exiting_yield_scan_max_age_sec
                and health['scan']['stamp_age_sec'] <= self.exiting_yield_scan_max_age_sec)

    def exiting_behavior_poll(self, now):
        if self.exiting_behavior_frame is not None or self.exiting_behavior_future is not None:
            return
        if (self.exiting_behavior_requested_at is not None and now-self.exiting_behavior_requested_at < 2.
                or not self.exiting_behavior_client.service_is_ready()):
            return
        self.exiting_behavior_requested_at = now
        try:
            future = self.exiting_behavior_client.call_async(
                GetParameters.Request(names=['robot_base_frame', 'backup.plugin', 'drive_on_heading.plugin']))
            self.exiting_behavior_future = future
            future.add_done_callback(self.exiting_behavior_response)
        except Exception:
            self.exiting_behavior_future = None

    @motion_locked
    def exiting_behavior_response(self, future):
        if future is not self.exiting_behavior_future:
            return
        self.exiting_behavior_future = None
        try:
            values = future.result().values
            frame, plugin = values[:2]
            if (frame.type == 4 and frame.string_value and plugin.type == 4
                    and plugin.string_value in ('nav2_behaviors::BackUp', 'nav2_behaviors/BackUp')):
                self.exiting_behavior_frame = frame.string_value
                self.exiting_return_behavior_verified = (len(values) == 3 and values[2].type == 4
                    and values[2].string_value in ('nav2_behaviors::DriveOnHeading', 'nav2_behaviors/DriveOnHeading'))
        except Exception:
            pass  # No verified behavior configuration means no backup.

    def exiting_behavior_axes_match(self):
        frame = self.exiting_behavior_frame
        return self.exiting_axes_match(frame, self.latest_scan.header.stamp)

    def exiting_axes_match(self, frame, at):
        if not frame:
            return False
        if frame == self.motion_base_frame:
            return True
        try:
            tf = self.exiting_yield_tf.lookup_transform(self.motion_base_frame, frame,
                Time.from_msg(at))
            p, q = tf.transform.translation, tf.transform.rotation
            stamp = tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
            scan_at = at.sec+at.nanosec/1e9
            return (all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w))
                    and math.hypot(p.x, p.y) < .01 and max(abs(q.x), abs(q.y), abs(q.z)) < .005
                    and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) < 1e-3
                    and (stamp == 0 or abs(stamp-scan_at) <= .1))
        except Exception:
            return False

    @motion_locked
    def exiting_backup_status(self, msg):
        self.exiting_foreign_backup_ids = {bytes(s.goal_info.goal_id.uuid)
            for s in msg.status_list if s.status in (1, 2, 3)}

    @motion_locked
    def exiting_return_status(self, msg):
        self.exiting_foreign_return_ids = {bytes(s.goal_info.goal_id.uuid)
            for s in msg.status_list if s.status in (1, 2, 3)}

    def exiting_scan_evidence(self, msg, received, now, ros_now):
        if msg is None or received is None:
            raise ValueError('YIELD_SCAN_MISSING')
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        if not (0 <= now-received <= self.exiting_yield_scan_max_age_sec
                and -.1 <= ros_now-stamp <= self.exiting_yield_scan_max_age_sec and stamp > 0):
            raise ValueError('YIELD_SCAN_STALE')
        if msg.time_increment*(len(msg.ranges)-1) > .1:
            raise ValueError('YIELD_SCAN_DURATION')
        if msg.header.frame_id == self.motion_base_frame:
            origin = (0., 0., 0.)
        else:
            try:
                tf = self.exiting_yield_tf.lookup_transform(
                    self.motion_base_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp))
            except Exception as exc:
                raise ValueError('YIELD_SENSOR_TF_UNAVAILABLE') from exc
            p, q = tf.transform.translation, tf.transform.rotation
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            tf_at = tf.header.stamp.sec + tf.header.stamp.nanosec/1e9
            if (not all(math.isfinite(v) for v in values)
                    or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) > 1e-3
                    or abs(q.x) > .01 or abs(q.y) > .01
                    or (tf_at != 0 and abs(tf_at-stamp) > .1)):
                raise ValueError('YIELD_SENSOR_TF_INVALID')
            origin = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        return ScanEvidence(msg, origin, inf_is_free=False, min_valid=3, min_fraction=0.)

    def exiting_yield_scene(self, now, ros_now):
        health = self.input_health()
        if not self.inputs_valid():
            raise ValueError('YIELD_POSE_OR_SCAN_INVALID')
        evidence = self.exiting_scan_evidence(self.latest_scan,
            self.input_trackers['scan'].received_at, now, ros_now)
        if evidence.reason != 'OK':
            raise ValueError('YIELD_'+evidence.reason)
        evidences = [evidence]
        if self.hokuyo_scan_topic:
            foot = self.exiting_scan_evidence(self.latest_hokuyo_scan,
                self.latest_hokuyo_receipt, now, ros_now)
            if foot.reason != 'OK':
                raise ValueError('YIELD_HOKUYO_'+foot.reason)
            upper_at = self.latest_scan.header.stamp.sec+self.latest_scan.header.stamp.nanosec/1e9
            lower_at = foot.scan.header.stamp.sec+foot.scan.header.stamp.nanosec/1e9
            if abs(upper_at-lower_at) > .2:
                raise ValueError('YIELD_SCANS_NOT_SYNCHRONIZED')
            # Foot returns veto a reverse even if the upper beam passes over it.
            evidences.append(foot)
        # AMCL may update slower than a stationary 0.5 s approach hold. Align
        # its still-valid map pose to this scan through new wheel odometry;
        # never substitute an old map pose directly for a moving robot.
        at = self.latest_scan.header.stamp.sec+self.latest_scan.header.stamp.nanosec/1e9
        with self.lift_body_lock:
            pose, child = self.exiting_yield_odometry.project(
                (self.robot_x, self.robot_y, self.robot_yaw), health['pose'].get('stamp_sec'),
                at, now, ros_now)
        if not self.exiting_axes_match(child, self.latest_scan.header.stamp):
            raise ValueError('YIELD_ODOM_BASE_FRAME_MISMATCH')
        self.exiting_yield_body_pose = pose
        # Use the upper scan for a consistent cluster history (no changing
        # centroid due to a second sensor observing different parts of legs).
        body_points = evidence.points()
        c, s = math.cos(pose[2]), math.sin(pose[2])
        world = body_points @ np.array([[c, s], [-s, c]]) + pose[:2]
        local = []
        half = self.door_width*.5-.05
        for x, y in world:
            lx, ly = self.world_to_elevator_local(float(x), float(y))
            if (abs(lx) <= half and -.8 <= ly <= 1.8
                    and not self.is_near_wall_on_static_map(float(x), float(y), .1)):
                local.append((lx, ly))
        return evidences, np.asarray(local).reshape(-1, 2)

    def exiting_yield_corridor(self, evidences, distance):
        dimensions = (self.robot_front_length, self.robot_rear_length,
                      self.robot_left_width, self.robot_right_width)
        points = reverse_samples(*dimensions, distance, self.exiting_yield_clearance_m)
        if not reverse_observed_free(evidences, points, dimensions, distance, self.exiting_yield_clearance_m):
            return False
        return self.exiting_map_corridor(points)

    def exiting_return_corridor(self, evidences, distance):
        dimensions = (self.robot_front_length, self.robot_rear_length,
                      self.robot_left_width, self.robot_right_width)
        points = straight_samples(*dimensions, distance, self.exiting_yield_clearance_m)
        if not straight_observed_free(evidences, points, dimensions, distance, self.exiting_yield_clearance_m):
            return False
        return self.exiting_map_corridor(points)

    def exiting_map_corridor(self, points):
        pose = self.exiting_control_pose()
        c, s = math.cos(pose[2]), math.sin(pose[2])
        world = points @ np.array([[c, s], [-s, c]]) + pose[:2]
        return not any(self.is_wall_like_on_static_map(float(x), float(y), radius=.05) for x, y in world)

    def record_exiting_yield_odom(self, msg, now):
        self.exiting_yield_odometry.observe(msg, now)

    def exiting_control_pose(self):
        return self.exiting_yield_body_pose or (self.robot_x, self.robot_y, self.robot_yaw)

    def exiting_yield_tick(self):
        if not getattr(self, 'exiting_yield_enabled', False):
            return
        if self.stop_active or self.shutdown_requested:
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            return
        if not self.entry_enabled or self.operation_finished:
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            if self.exiting_yield_stage != 'IDLE': self.request_motion_stop('YIELD_OWNER_STOPPED')
            return
        if getattr(self, 'preboard_data_waiting', False) or not self.elevator_geometry_valid:
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            if self.exiting_yield_stage != 'IDLE': self.request_motion_stop('YIELD_GEOMETRY_OR_LOCK_LOST')
            return
        now, ros_now = self.lift_times()
        self.exiting_behavior_poll(now)
        stage = self.exiting_yield_stage
        expected = {'BACKING': 'YIELD_BACKING', 'RETURNING': 'YIELD_RETURNING',
                    'WAIT_RETURN_STOP': 'YIELD_WAIT_RETURN_STOP'}
        if stage in expected and self.operation_phase != expected[stage]:
            self.request_motion_stop('YIELD_OWNER_PHASE_LOST'); return
        if stage == 'IDLE' and self.operation_phase != 'WAIT_INITIAL_OPEN':
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            return
        if self.doorway_region() != 'OUTSIDE':
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            if stage != 'IDLE': self.request_motion_stop('YIELD_BODY_LEFT_OUTSIDE')
            return
        # Status can arrive before the acceptance reply supplies our UUID.
        # Resolve ownership when checking, rather than retaining that race as
        # a foreign goal until the server's next status publication.
        other_backups = (self.exiting_foreign_backup_ids | self.exiting_foreign_return_ids) - {self.nav_goal_uuid}
        if stage != 'IDLE' and (not self.stop_route.verified or self.lift_foreign_active_ids
                               or (other_backups and not self.nav_pending)):
            self.request_motion_stop('YIELD_STOP_ROUTE_OR_FOREIGN_GOAL'); return
        if stage != 'IDLE' and not self.lift_imu_readiness.ready(now, ros_now):
            self.request_motion_stop('YIELD_IMU_UNAVAILABLE'); return
        try:
            evidences, points = self.exiting_yield_scene(now, ros_now)
        except ValueError as exc:
            self.exiting_yield_ready = False
            self.exiting_yield_reason = str(exc)
            self.exiting_approach.reset()
            if stage != 'IDLE': self.request_motion_stop(str(exc))
            return
        pose = self.exiting_control_pose()
        if max(self.world_to_elevator_local(x, y)[1]
               for x, y in self.robot_footprint_corners(*pose)) >= -.05:
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            if stage != 'IDLE': self.request_motion_stop('YIELD_TIMED_BODY_LEFT_OUTSIDE')
            return
        # Waiting stationary outside for people/the door has no time limit.
        # A return drive keeps its own bounded execution time, excluding that wait.
        motion_started = (getattr(self, 'exiting_yield_return_started', self.exiting_yield_started)
                          if stage in ('RETURNING', 'WAIT_RETURN_STOP') else self.exiting_yield_started)
        if (stage not in ('IDLE', 'WAIT_CLEAR')
                and now-motion_started > self.exiting_yield_timeout_sec):
            self.request_motion_stop('YIELD_WAIT_TIMEOUT'); return
        if stage != 'IDLE' and self.exiting_yield_wait_geometry != self.exiting_yield_geometry():
            self.request_motion_stop('YIELD_WAIT_GEOMETRY_CHANGED'); return
        if stage == 'RETURNING':
            self.monitor_exiting_return(evidences, points, now, ros_now)
            return
        if stage == 'BACKING':
            if (self.lift_body_received is None or self.lift_body_stamp is None
                    or not 0 <= now-self.lift_body_received <= .5
                    or not -.1 <= ros_now-self.lift_body_stamp <= .5):
                self.request_motion_stop('YIELD_ODOM_UNAVAILABLE'); return
            start = self.exiting_yield_start_pose
            delta = np.array([pose[0]-start[0], pose[1]-start[1]])
            heading = np.array([math.cos(start[2]), math.sin(start[2])])
            progress = -float(delta @ heading)
            lateral = abs(float(delta @ np.array([-heading[1], heading[0]])))
            yaw = abs(math.atan2(math.sin(pose[2]-start[2]), math.cos(pose[2]-start[2])))
            remaining = max(.02, self.exiting_yield_distance_m-progress)
            if (now-self.exiting_yield_started > self.exiting_yield_distance_m/self.exiting_yield_speed_mps+3.
                    or progress < -.05 or progress > self.exiting_yield_distance_m+.08
                    or lateral > .08 or yaw > .1
                    or not self.exiting_yield_corridor(evidences, remaining)):
                self.request_motion_stop('YIELD_REVERSE_CORRIDOR_OR_PROGRESS_LOST')
            return
        if not self.lift_body_stopped(now, ros_now):
            self.exiting_yield_ready = False
            self.exiting_approach.reset()
            self.exiting_yield_clear_since = None
            return
        if stage == 'WAIT_RETURN_STOP':
            if not self.exiting_at_wait_pose():
                self.request_motion_stop('YIELD_RETURN_POSE_MISMATCH')
            elif (self.get_door_state()[1]
                    and sum(-.8 <= y <= .8 for _, y in points) < self.exiting_yield_min_points):
                self.finish_exiting_yield()
            return
        if stage == 'WAIT_CLEAR':
            occupied = sum(-.8 <= y <= .8 for _, y in points) >= self.exiting_yield_min_points
            if occupied or not self.get_door_state()[1]:
                self.exiting_yield_clear_since = None
            elif self.exiting_yield_clear_since is None:
                self.exiting_yield_clear_since = now
            elif now-self.exiting_yield_clear_since >= self.exiting_yield_clear_sec:
                if self.exiting_yield_return_to_wait and self.exiting_yield_backed:
                    self.begin_exiting_return(evidences, now)
                else:
                    self.finish_exiting_yield()
            return
        self.exiting_yield_ready = True
        self.exiting_yield_reason = 'READY'
        if self.exiting_yield_used or self.navigation_unresolved():
            return
        raw, opened, _, _ = self.get_door_state()
        if self.path_checking and not opened:
            # A planner has not moved the robot. Discard its result while the
            # stationary outside observer distinguishes an approaching person.
            self.invalidate_exiting_entry_plan()
            self.safety_event('exiting_yield_entry_plan_deferred')
        if opened: self.exiting_yield_open_at = now
        if (raw not in ('OPEN', 'BLOCKED') or not self.door_source_valid
                or self.last_door_state_time is None or now-self.last_door_state_time > 1.
                or self.exiting_yield_open_at is None or now-self.exiting_yield_open_at > 5.):
            self.exiting_approach.reset(); return
        at = self.latest_scan.header.stamp.sec+self.latest_scan.header.stamp.nanosec/1e9
        event = self.exiting_approach.observe(points, at, pose)
        if event:
            self.begin_exiting_yield(evidences, event, now)

    def begin_exiting_yield(self, evidences, event, now):
        self.exiting_yield_used = True  # At most one bounded backup per start request.
        self.exiting_yield_started = now
        pose = self.exiting_control_pose()
        self.exiting_yield_wait_pose = pose
        self.exiting_yield_wait_geometry = self.exiting_yield_geometry()
        self.exiting_yield_stage = 'WAIT_CLEAR'
        self.operation_phase = 'YIELD_WAIT_CLEAR'
        self.invalidate_exiting_entry_plan()
        self.safety_event('exiting_yield_detected', **event)
        self.stop_route.poll()
        facing_inward = (math.cos(pose[2])*self.inside_axis_x
                         + math.sin(pose[2])*self.inside_axis_y) >= math.cos(.2)
        checks = (
            (not self.stop_active and not self.shutdown_requested and self.stop_route.verified,
             'STOP_ROUTE', '停止経路が未確認'),
            (not self.navigation_unresolved() and not self.lift_foreign_active_ids
             and not ((self.exiting_foreign_backup_ids | self.exiting_foreign_return_ids) - {self.nav_goal_uuid}),
             'OTHER_GOAL', '他の走行目標を確認中'),
            (self.sweep_admission_ready() and (self.watchdog_interval is None
             or self.watchdog_interval <= self.watchdog_max_gap_sec), 'MONITOR', '走行監視が未確認'),
            (self.exiting_backup_client.server_is_ready(), 'BACKUP_SERVER', '後退機能の準備待ち'),
            (facing_inward and self.exiting_behavior_axes_match(), 'BACKUP_FRAME', '後退する向きが未確認'),
            (self.lift_imu_readiness.ready(now, self.lift_times()[1]), 'IMU', 'IMUが未確認'),
            (self.exiting_yield_corridor(evidences, self.exiting_yield_distance_m),
             'REVERSE_CORRIDOR', '後方の障害物、または未観測領域あり'))
        blocked = [(code, text) for ready, code, text in checks if not ready]
        if blocked:
            self.exiting_yield_reason = ' / '.join(code for code, _ in blocked)
            self.safety_event('exiting_yield_wait_only', reason=self.exiting_yield_reason)
            self.publish_status('降車者の接近を検知：後退せず待ちます（'
                                + ' / '.join(text for _, text in blocked) + '）')
            return
        self.exiting_yield_start_pose = pose
        self.exiting_yield_stage = 'BACKING'
        self.exiting_yield_ready = False
        self.exiting_yield_reason = 'BACKING'
        self.operation_phase = 'YIELD_BACKING'
        self.nav_token += 1
        token = self.nav_token
        self.nav_pending, self.nav_terminal, self.goal_sent = True, False, True
        self.nav_request_at = now
        self.nav_active_at = self.nav_goal_uuid = None
        self.cancel_state, self.cancel_requested_at = 'NONE', None
        goal = BackUp.Goal()
        goal.target.x = -self.exiting_yield_distance_m
        goal.speed = self.exiting_yield_speed_mps
        goal.time_allowance.sec = math.ceil(self.exiting_yield_distance_m/self.exiting_yield_speed_mps+2.)
        self.safety_event('exiting_yield_backup_requested', distance_m=self.exiting_yield_distance_m,
                          speed_mps=self.exiting_yield_speed_mps)
        self.publish_status('降車者に通路を譲るため、後方を確認して低速で後退します')
        try:
            future = self.exiting_backup_client.send_goal_async(goal)
            future.add_done_callback(lambda f: self.accept_navigation(f, 0., 0., 'yield_backup', token))
        except Exception as exc:
            self.request_motion_stop('YIELD_BACKUP_SEND_EXCEPTION '+str(exc))

    def invalidate_exiting_entry_plan(self):
        self.motion_epoch += 1
        self.path_checking = self.goal_sent = False
        self.lift_pending_entry = self.entry_path_retry_due = None
        self.entry_path_retry_count = 0
        self.current_goal_x = self.current_goal_y = self.manual_goal_yaw = None
        if getattr(self, 'selection_stability', None): self.selection_stability.reset()
        self.clear_candidate_evaluation('EXITING_PERSON_APPROACH')

    def exiting_yield_result(self, result):
        if result.status != 4 or getattr(result.result, 'error_code', 1) != 0:
            self.request_motion_stop('YIELD_BACKUP_FAILED'); return
        self.exiting_yield_stage = 'WAIT_CLEAR'
        self.exiting_yield_backed = True
        self.exiting_yield_reason = 'WAIT_BODY_STOP_AND_CLEAR'
        self.operation_phase = 'YIELD_WAIT_CLEAR'
        self.exiting_yield_clear_since = None
        self.reset_lift_body_quiet()
        self.safety_event('exiting_yield_backup_complete')
        self.publish_status('後退完了：車体停止と降車者の通過を待ちます')

    def exiting_yield_geometry(self):
        return tuple(getattr(self, key, None) for key in (
            'map_yaml_path', 'door_center_x', 'door_center_y', 'door_axis_x', 'door_axis_y',
            'inside_axis_x', 'inside_axis_y'))

    def exiting_at_wait_pose(self):
        target = self.exiting_yield_wait_pose
        if target is None:
            return False
        pose = self.exiting_control_pose()
        yaw = abs(math.atan2(math.sin(pose[2]-target[2]), math.cos(pose[2]-target[2])))
        return (math.hypot(pose[0]-target[0], pose[1]-target[1])
                <= self.exiting_yield_return_position_tolerance_m
                and yaw <= self.exiting_yield_return_yaw_tolerance_rad)

    def begin_exiting_return(self, evidences, now):
        target = self.exiting_yield_wait_pose
        if target is None or not all(math.isfinite(v) for v in target):
            self.request_motion_stop('YIELD_RETURN_TARGET_MISSING'); return
        pose = self.exiting_control_pose()
        delta = np.array([target[0]-pose[0], target[1]-pose[1]])
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        distance = float(delta @ heading)
        lateral = abs(float(delta @ np.array([-heading[1], heading[0]])))
        yaw = abs(math.atan2(math.sin(pose[2]-target[2]), math.cos(pose[2]-target[2])))
        if (lateral > self.exiting_yield_return_position_tolerance_m
                or yaw > self.exiting_yield_return_yaw_tolerance_rad
                or distance < -self.exiting_yield_return_position_tolerance_m
                or distance > self.exiting_yield_distance_m+.08
                or max(self.world_to_elevator_local(x, y)[1]
                       for x, y in self.robot_footprint_corners(target[0], target[1], pose[2])) >= -.05):
            self.request_motion_stop('YIELD_RETURN_TARGET_OR_ALIGNMENT_INVALID'); return
        if self.exiting_at_wait_pose():
            self.exiting_yield_returned = True
            self.finish_exiting_yield()
            return
        if distance <= 0:
            self.request_motion_stop('YIELD_RETURN_DISTANCE_INVALID'); return
        self.stop_route.poll()
        ready = (not self.stop_active and not self.shutdown_requested and self.entry_enabled
                 and not self.operation_finished and self.stop_route.verified and not self.navigation_unresolved()
                 and not self.lift_foreign_active_ids
                 and not ((self.exiting_foreign_backup_ids | self.exiting_foreign_return_ids) - {self.nav_goal_uuid})
                 and self.exiting_return_behavior_verified and self.exiting_behavior_axes_match()
                 and self.exiting_return_client.server_is_ready() and self.sweep_admission_ready()
                 and (self.watchdog_interval is None or self.watchdog_interval <= self.watchdog_max_gap_sec)
                 and self.exiting_return_corridor(evidences, distance)
                 and self.lift_body_stopped(*self.lift_times()))
        if not ready:
            self.exiting_yield_clear_since = None
            self.exiting_yield_reason = 'WAIT_RETURN_CORRIDOR_OR_SERVER'
            self.publish_status('元の待機位置への復帰待ち：前方の空き・走行条件を確認しています')
            return
        self.exiting_yield_stage, self.operation_phase = 'RETURNING', 'YIELD_RETURNING'
        self.exiting_yield_reason = 'RETURNING_TO_WAIT_POSE'
        self.exiting_yield_return_start = pose
        self.exiting_yield_return_distance, self.exiting_yield_return_started = distance, now
        self.exiting_yield_ready = False
        self.nav_token += 1
        token = self.nav_token
        self.nav_pending, self.nav_terminal, self.goal_sent = True, False, True
        self.nav_request_at = now
        self.nav_active_at = self.nav_goal_uuid = None
        self.cancel_state, self.cancel_requested_at = 'NONE', None
        goal = DriveOnHeading.Goal()
        goal.target.x = distance
        goal.speed = self.exiting_yield_speed_mps
        goal.time_allowance.sec = math.ceil(distance/self.exiting_yield_speed_mps+2.)
        self.safety_event('exiting_yield_return_requested', wait_pose=target,
                          distance_m=distance, speed_mps=self.exiting_yield_speed_mps)
        self.publish_status('降車者の通過を確認：後退前の待機位置へ低速で戻ります')
        try:
            future = self.exiting_return_client.send_goal_async(goal)
            future.add_done_callback(lambda f: self.accept_navigation(f, 0., 0., 'yield_return', token))
        except Exception as exc:
            self.request_motion_stop('YIELD_RETURN_SEND_EXCEPTION '+str(exc))

    def monitor_exiting_return(self, evidences, points, now, ros_now):
        if (self.lift_body_received is None or self.lift_body_stamp is None
                or not 0 <= now-self.lift_body_received <= .5
                or not -.1 <= ros_now-self.lift_body_stamp <= .5):
            self.request_motion_stop('YIELD_ODOM_UNAVAILABLE'); return
        start = self.exiting_yield_return_start
        pose = self.exiting_control_pose()
        delta = np.array([pose[0]-start[0], pose[1]-start[1]])
        heading = np.array([math.cos(start[2]), math.sin(start[2])])
        progress = float(delta @ heading)
        lateral = abs(float(delta @ np.array([-heading[1], heading[0]])))
        yaw = abs(math.atan2(math.sin(pose[2]-start[2]), math.cos(pose[2]-start[2])))
        if (not self.get_door_state()[1]
                or sum(-.8 <= y <= .8 for _, y in points) >= self.exiting_yield_min_points):
            self.request_motion_stop('YIELD_RETURN_DOOR_OR_PERSON'); return
        if (now-self.exiting_yield_return_started > self.exiting_yield_return_distance/self.exiting_yield_speed_mps+3.
                or progress < -.05 or progress > self.exiting_yield_return_distance+.08
                or lateral > .08 or yaw > .1
                or not self.exiting_return_corridor(evidences,
                    max(.02, self.exiting_yield_return_distance-progress))):
            self.request_motion_stop('YIELD_RETURN_CORRIDOR_OR_PROGRESS_LOST')

    def exiting_return_result(self, result):
        if result.status != 4 or getattr(result.result, 'error_code', 1) != 0:
            self.request_motion_stop('YIELD_RETURN_FAILED'); return
        self.exiting_yield_stage = 'WAIT_RETURN_STOP'
        self.operation_phase = 'YIELD_WAIT_RETURN_STOP'
        self.exiting_yield_reason = 'WAIT_STOP_AT_ORIGINAL_POSE'
        self.reset_lift_body_quiet()
        self.safety_event('exiting_yield_return_complete')
        self.publish_status('待機位置への復帰目標到達：位置・向き・車体停止を確認中')

    def finish_exiting_yield(self):
        self.exiting_yield_returned |= self.exiting_yield_return_to_wait and self.exiting_yield_backed
        self.exiting_yield_stage, self.operation_phase = 'IDLE', 'WAIT_INITIAL_OPEN'
        self.exiting_yield_ready = True
        self.exiting_yield_reason = 'READY'
        self.exiting_approach.reset()
        self.door_initial_open_confirmed_at = self.door_wait_start_time = None
        self.exiting_person_wait_start_time = self.exiting_person_clear_start_time = None
        self.exiting_person_stationary_start_time = self.last_exiting_person_center = None
        self.safety_event('exiting_yield_clear', returned_to_wait=self.exiting_yield_returned)
        self.publish_status('待機位置への復帰・停止・開扉を確認：入室条件を調べ直します'
            if self.exiting_yield_returned else '降車者の通過・車体停止・開扉を確認：入室条件を調べ直します')

    def exiting_yield_snapshot(self):
        return dict(enabled=self.exiting_yield_enabled, stage=self.exiting_yield_stage,
                    used=self.exiting_yield_used, ready=self.exiting_yield_ready,
                    reason=self.exiting_yield_reason, return_to_wait=self.exiting_yield_return_to_wait,
                    wait_pose=self.exiting_yield_wait_pose, returned_to_wait=self.exiting_yield_returned)
