"""Optional journey gate for Entry; no automatic resume or elevator commands."""
import json
import math
import threading
import time

from nav_msgs.msg import Odometry
from action_msgs.msg import GoalStatusArray
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_msgs.msg import String, Bool

from .lift_cycle import LiftCycle
from .lift_readiness import ImuReadiness
from .motion_watchdog import motion_locked

PREBOARD_PHASES = ('WAIT_INITIAL_OPEN', 'WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN')


class LiftCycleLink:
    def setup_lift_cycle(self):
        defaults = dict(lift_cycle_enabled=False, lift_start_after_body_stop=False, lift_exit_door_after_imu_stop=False, lift_auto_exit_after_stop_open=False, lift_allow_closed_continuation=False, lift_imu_state_topic='/elevator_imu_monitor/state',
                        lift_floor_confirmation_topic='/elevator_floor_confirmation',
                        lift_imu_freshness_sec=1.5, lift_wait_timeout_sec=120.,
                        lift_min_motion_sec=2., lift_stop_hold_sec=1.,
                        lift_body_stop_hold_sec=.5, lift_startup_settle_sec=1.,
                        lift_require_human_destination=False, preboard_data_wait_enabled=False)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
            setattr(self, key, self.get_parameter(key).value)
        if type(self.lift_cycle_enabled) is not bool:
            raise ValueError('lift_cycle_enabled must be boolean')
        if type(self.preboard_data_wait_enabled) is not bool:
            raise ValueError('preboard_data_wait_enabled must be boolean')
        if self.preboard_data_wait_enabled and not self.stop_latching_enabled:
            raise ValueError('preboard data waiting requires the dedicated persistent stop lock')
        self.preboard_data_waiting = False
        self.preboard_data_wait_reasons = []
        self.preboard_data_wait_started = None
        self.lift_cycle = LiftCycle(self.lift_imu_freshness_sec, self.lift_wait_timeout_sec,
                                    self.lift_min_motion_sec, self.lift_stop_hold_sec,
                                    exit_door_after_stop=self.lift_exit_door_after_imu_stop,
                                    auto_exit_after_stop_open=self.lift_auto_exit_after_stop_open,
                                    allow_closed_continuation=self.lift_allow_closed_continuation,
                                    start_after_body_stop=self.lift_start_after_body_stop)
        if self.lift_require_human_destination and self.lift_auto_exit_after_stop_open:
            raise ValueError('Human destination confirmation requires automatic authorization disabled')
        if not math.isfinite(self.lift_body_stop_hold_sec) or self.lift_body_stop_hold_sec <= 0:
            raise ValueError('lift_body_stop_hold_sec must be positive')
        self.lift_body_lock = threading.RLock()
        self.lift_body_quiet_at = self.lift_body_received = self.lift_body_stamp = None
        self.lift_board_wait_at = self.lift_exit_wait_at = None
        self.lift_startup_since = None
        self.lift_foreign_active_ids = set()
        self.lift_nav_status_seen = False
        self.lift_imu_readiness = ImuReadiness(self.get_clock().now().nanoseconds/1e9,
                                            self.lift_imu_freshness_sec)
        if not math.isfinite(self.lift_startup_settle_sec) or self.lift_startup_settle_sec <= 0:
            raise ValueError('lift_startup_settle_sec must be positive')
        if not self.lift_cycle_enabled:
            return
        if not self.use_full_door_cycle or not self.use_door_open_check:
            raise ValueError('lift cycle requires full door cycle and door observation')
        self.lift_imu_sub = self.create_subscription(String, self.lift_imu_state_topic,
                self.lift_imu_callback, 10, callback_group=self.safety_group)
        self.lift_floor_sub = self.create_subscription(String, self.lift_floor_confirmation_topic,
                self.lift_floor_callback, 10, callback_group=self.safety_group)
        # Passive stop evidence must keep updating while geometry/planner
        # callbacks hold the motion lock. This callback cannot command motion.
        self.lift_body_group = MutuallyExclusiveCallbackGroup()
        self.lift_odom_sub = self.create_subscription(Odometry, self.odom_topic,
                self.lift_odom_callback, 10, callback_group=self.lift_body_group)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.lift_nav_status_sub = self.create_subscription(GoalStatusArray,
                '/navigate_to_pose/_action/status', self.lift_nav_status_callback,
                status_qos, callback_group=self.safety_group)
        self.lift_timer = self.create_timer(.1, self.lift_tick,
                callback_group=self.safety_group, clock=self.safety_clock)

    def lift_times(self):
        return time.monotonic(), self.get_clock().now().nanoseconds / 1e9

    def reset_lift_cycle(self):
        if getattr(self, 'reset_post_entry_update', None):
            self.reset_post_entry_update()
        self.lift_cycle = LiftCycle(self.lift_imu_freshness_sec, self.lift_wait_timeout_sec,
                                    self.lift_min_motion_sec, self.lift_stop_hold_sec,
                                    exit_door_after_stop=self.lift_exit_door_after_imu_stop,
                                    auto_exit_after_stop_open=self.lift_auto_exit_after_stop_open,
                                    allow_closed_continuation=self.lift_allow_closed_continuation,
                                    start_after_body_stop=self.lift_start_after_body_stop)
        self.lift_board_wait_at = self.lift_exit_wait_at = None

    @motion_locked
    def lift_imu_callback(self, msg):
        try:
            packet = json.loads(msg.data)
        except (ValueError, TypeError):
            packet = {}
        now, ros_now = self.lift_times()
        self.lift_imu_readiness.observe(packet, now, ros_now)
        if self.stop_active or getattr(self, 'shutdown_requested', False):
            return
        context = {}
        if self.lift_cycle.allow_closed_continuation and self.lift_cycle.phase == 'WAIT_DESTINATION':
            raw, opened, closed, _ = self.get_door_state()
            context = dict(
                closed=raw == 'CLOSED' and closed and not opened,
                door_observed_at=self.last_door_state_time,
                continuation_safe=(self.operation_phase == 'WAIT_DESTINATION'
                    and not self.operation_finished and not self.path_checking
                    and not self.navigation_unresolved() and not self.lift_foreign_active_ids
                    and self.arrival_map_stage is None and not self.arrival_map_ready
                    and self.inputs_valid() and self.doorway_region() == 'INSIDE'
                    and self.lift_body_stopped(now, ros_now)))
        previous_leg = self.lift_cycle.leg_id
        self.lift_cycle.receive(packet, now, ros_now, **context)
        if self.lift_cycle.leg_id > previous_leg:
            self.safety_event('lift_closed_continuation', lift_cycle=self.lift_cycle.snapshot())
            self.publish_status('閉扉中の再昇降を検知：前の到着候補を破棄し、次の停止を待ちます')
        self.lift_fault_stop()

    @motion_locked
    def lift_floor_callback(self, msg):
        if self.stop_active or getattr(self, 'shutdown_requested', False):
            return
        try:
            packet = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(packet,dict):return
        accepted = (not getattr(self,'lift_require_human_destination',False)
                    or packet.get('source')=='human_operator') and self.lift_cycle.confirm(packet, *self.lift_times())
        self.safety_event('floor_confirmation', accepted=accepted,
                          source=str(packet.get('source','')),floor=str(packet.get('floor','')),
                          lift_cycle=self.lift_cycle.snapshot())

    def lift_odom_callback(self, msg):
        with self.lift_body_lock:
            self._observe_lift_odom(msg)

    def _observe_lift_odom(self, msg):
        now, ros_now = self.lift_times()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        values = [getattr(v, axis) for v in (msg.twist.twist.linear, msg.twist.twist.angular)
                  for axis in ('x', 'y', 'z')]
        valid = (all(math.isfinite(v) for v in values) and stamp > 0
                 and -.1 <= ros_now - stamp <= .5
                 and (self.lift_body_stamp is None or stamp > self.lift_body_stamp))
        if not valid:
            self.lift_body_quiet_at = None
            return
        if self.lift_body_received is not None and (now - self.lift_body_received > .5
                or stamp - self.lift_body_stamp > .5):
            self.lift_body_quiet_at = None
        self.lift_body_received, self.lift_body_stamp = now, stamp
        # Passive, stamped pose history for preboarding courtesy motion. It
        # cannot command motion and shares this body's evidence lock.
        if getattr(self, 'exiting_yield_enabled', False):
            self.record_exiting_yield_odom(msg, now)
        quiet = max(abs(v) for v in values[:3]) < .005 and max(abs(v) for v in values[3:]) < .01
        if not quiet:
            self.lift_body_quiet_at = None
        elif self.lift_body_quiet_at is None:
            self.lift_body_quiet_at = now

    def lift_body_stopped(self, now, ros_now):
        with self.lift_body_lock:
            return self._lift_body_stopped(now, ros_now)

    def reset_lift_body_quiet(self):
        with self.lift_body_lock:
            self.lift_body_quiet_at = None

    def _lift_body_stopped(self, now, ros_now):
        return (self.lift_body_received is not None and self.lift_body_stamp is not None
                and 0 <= now - self.lift_body_received <= .5
                and -.1 <= ros_now - self.lift_body_stamp <= .5
                and self.lift_body_quiet_at is not None
                and now - self.lift_body_quiet_at >= self.lift_body_stop_hold_sec)

    def lift_fault_stop(self):
        if self.lift_cycle.phase == 'FAULT' and not self.stop_active:
            self.request_motion_stop(self.lift_cycle.reason)

    @motion_locked
    def lift_nav_status_callback(self, msg):
        self.lift_nav_status_seen = True
        own = self.nav_goal_uuid
        self.lift_foreign_active_ids = {bytes(s.goal_info.goal_id.uuid).hex()
            for s in msg.status_list if s.status in (1, 2, 3)
            and bytes(s.goal_info.goal_id.uuid) != own}

    def lift_startup_snapshot(self):
        now, ros_now = self.lift_times()
        checks = dict(imu=self.lift_imu_readiness.ready(now, ros_now),
                      nav_server=self.nav_client.server_is_ready(),
                      own_navigation_terminal=not self.navigation_unresolved(),
                      no_foreign_active_goal=not self.lift_foreign_active_ids,
                      evaluator=self.sweep_admission_ready(),
                      stop_route=self.stop_route.verified,
                      departure_map=(not (getattr(self,'switch_map_before_exit',False)
                                         or getattr(self,'switch_map_after_exit',False)) or self.departure_map_ready()),
                      inputs=self.inputs_valid(), door_open=self.get_door_state()[1],
                      outside=self.doorway_region() == 'OUTSIDE',
                      body_stopped=self.lift_body_stopped(now, ros_now),
                      not_shutting_down=not getattr(self, 'shutdown_requested', False))
        if not all(checks.values()):
            self.lift_startup_since = None
        elif self.lift_startup_since is None:
            self.lift_startup_since = now
        stable = self.lift_startup_since is not None and now-self.lift_startup_since >= self.lift_startup_settle_sec
        return dict(ready=all(checks.values()) and stable, checks=checks, stable=stable,
                    foreign_active_ids=sorted(self.lift_foreign_active_ids),
                    nav_status_seen=self.lift_nav_status_seen,
                    external_goal_absence_verified=False)

    def lift_start_ready(self):
        return self.lift_startup_snapshot()['ready']

    @motion_locked
    def preboard_wait_tick(self):
        """Pause an accepted, stationary preboarding task without ending it."""
        if (not getattr(self, 'preboard_data_wait_enabled', False)
                or not self.entry_enabled or self.operation_finished
                or self.operation_phase not in PREBOARD_PHASES
                or self.stop_active or self.shutdown_requested):
            return False
        now, ros = self.lift_times()
        evaluation_fresh = (not getattr(self, 'sweep_monitor_enabled', False)
            or (self.sweep_gate.received is not None and now-self.sweep_gate.received <= self.sweep_gate.timeout))
        reasons = [name for name, ready in (
            ('IMU', self.lift_imu_readiness.ready(now, ros)),
            ('EVALUATOR', evaluation_fresh), ('SCAN_POSE', self.inputs_valid())) if not ready]
        waiting = getattr(self, 'preboard_data_waiting', False)
        if not reasons and not waiting:
            return False
        # Never turn an unresolved drive into an automatically resumable wait.
        if self.navigation_unresolved():
            self.request_motion_stop('PREBOARD_DATA_LOST_DURING_NAVIGATION')
            return True
        if (self.input_health()['pose']['valid'] and self.doorway_region() != 'OUTSIDE'):
            self.request_motion_stop('PREBOARD_WAIT_BODY_NOT_OUTSIDE')
            return True
        if not waiting:
            self.preboard_data_waiting = True
            self.preboard_data_wait_started = now
            self.motion_epoch += 1
            self.path_checking = False
            self.lift_pending_entry = None
            self.entry_path_retry_due = None
            self.entry_path_retry_count = 0
            self.current_goal_x = self.current_goal_y = self.manual_goal_yaw = None
            self.door_initial_open_confirmed_at = self.door_wait_start_time = None
            self.exiting_person_wait_start_time = self.exiting_person_clear_start_time = None
            self.exiting_person_stationary_start_time = self.last_exiting_person_center = None
            if getattr(self, 'selection_stability', None):
                self.selection_stability.reset()
            self.clear_candidate_evaluation('PREBOARD_DATA_WAIT')
            self.safety_event('preboard_data_wait_begin', missing=reasons)
        self.preboard_data_wait_reasons = reasons
        self.emit_stop()
        self.stop_route.poll()
        if not reasons and self.lift_start_ready():
            # This releases only this temporary wait, never a manual/fault stop.
            self.preboard_data_waiting = False
            self.preboard_data_wait_reasons = []
            self.safety_lock_pub.publish(Bool(data=False))
            self.safety_event('preboard_data_wait_recovered',
                              waited_sec=now-self.preboard_data_wait_started)
            self.publish_status('乗車前の入力・開扉・車体停止を再確認：候補と経路を調べ直します')
        else:
            self.publish_status('乗車前のデータ待ち（走行停止・開始要求は保持）：'
                                + (' / '.join(reasons) if reasons else '新しい開扉・車体停止・開始条件'))
        return True

    @motion_locked
    def lift_tick(self):
        self.lift_startup_snapshot()
        if self.stop_active:
            if self.lift_cycle.active and self.lift_cycle.phase != 'FAULT':
                self.lift_cycle.fail('OWNER_STOPPED')
            return
        now, ros_now = self.lift_times()
        if self.preboard_wait_tick():
            return
        if (self.operation_phase in ('WAIT_INITIAL_OPEN', 'WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN')
                and self.entry_enabled and not self.operation_finished):
            evaluation_fresh = (not getattr(self, 'sweep_monitor_enabled', False)
                    or (self.sweep_gate.received is not None
                        and now - self.sweep_gate.received <= self.sweep_gate.timeout))
            if (not self.lift_imu_readiness.ready(now, ros_now)
                    or not evaluation_fresh or not self.inputs_valid()):
                self.request_motion_stop('LIFT_PREBOARD_DATA_UNAVAILABLE')
                return
        if self.operation_phase in ('ENTERING', 'WAIT_BOARD_STOP') and not self.lift_imu_readiness.ready(now, ros_now):
            self.request_motion_stop('LIFT_IMU_UNAVAILABLE_DURING_BOARDING')
            return
        if (self.operation_phase in ('WAIT_BOARD_STOP', 'WAIT_CLOSE', 'WAIT_LIFT_START', 'WAIT_LIFT_STOP',
                                     'WAIT_DESTINATION', 'WAIT_REOPEN', 'WAIT_EXIT_STOP')
                and getattr(self, 'sweep_monitor_enabled', False) and not self.sweep_admission_ready()):
            self.request_motion_stop('LIFT_EVALUATION_UNAVAILABLE')
            return
        if self.operation_phase == 'WAIT_BOARD_STOP':
            if self.lift_board_wait_at is None:
                self.lift_board_wait_at = now
            if now - self.lift_board_wait_at > self.lift_wait_timeout_sec:
                self.request_motion_stop('BOARD_BODY_STOP_TIMEOUT')
            elif self.inputs_valid() and self.doorway_region() == 'INSIDE' and self.lift_body_stopped(now, ros_now):
                if getattr(self, 'post_entry_update_pending', lambda: False)():
                    return
                self.lift_cycle.arm(now, ros_now)
                self.operation_phase = self.lift_cycle.phase
                self.publish_status('乗車・車体停止を確認：新しいIMUで静止・発進を待ちます'
                    if self.lift_cycle.start_after_body_stop else
                    '乗車・車体停止を確認：閉扉と新しいIMU観測を待ちます')
            return
        if not self.lift_cycle.active:
            return
        if self.operation_finished:
            self.lift_cycle.fail('LIFT_OWNER_FINISHED_BEFORE_BODY_EXIT')
            self.lift_fault_stop()
            return
        if getattr(self, 'arrival_map_stage', None) is not None:
            self.lift_cycle.tick(now, ros_now)
            self.lift_fault_stop()
            return
        _, opened, closed, _ = self.get_door_state()
        if (getattr(self, 'exit_door_check_once', False)
                and self.operation_phase in ('EXITING', 'WAIT_EXIT_STOP')):
            # An admitted exit goal keeps its OPEN commitment; IMU checks still run.
            opened = closed = False
        previously_confirmed = self.lift_cycle.confirmed
        door_stamps = [getattr(self, 'last_door_'+key+'_stamp', None) for key in ('scan', 'pose')]
        door_stamp = min(door_stamps) if all(type(s) in (float, int) and math.isfinite(s)
                                           and -.1 <= ros_now-s <= self.lift_cycle.freshness
                                           for s in door_stamps) else None
        self.lift_cycle.tick(now, ros_now, closed=closed, opened=opened,
                            door_observed_at=getattr(self, 'last_door_state_time', None),
                            door_sample_stamp_ros=door_stamp)
        if (self.lift_cycle.auto_exit_after_stop_open and not previously_confirmed
                and self.lift_cycle.confirmed):
            self.safety_event('automatic_exit_authorized', source='imu_stop_and_fresh_open',
                              lift_cycle=self.lift_cycle.snapshot())
            self.publish_status('IMU停止と停止後の開扉を確認：承認操作なしで退出準備へ進みます')
        self.lift_fault_stop()
        if self.stop_active:
            return
        if self.operation_phase == 'WAIT_EXIT_STOP':
            if not self.lift_cycle.can_exit(now, ros_now):
                self.request_motion_stop('LIFT_EXIT_AUTHORIZATION_LOST')
            elif now - self.lift_exit_wait_at > self.lift_wait_timeout_sec:
                self.request_motion_stop('EXIT_BODY_STOP_TIMEOUT')
            elif self.inputs_valid() and self.doorway_region() == 'OUTSIDE' and self.lift_body_stopped(now, ros_now):
                self.lift_cycle.phase = 'COMPLETE'
                self.lift_cycle.confirmed = False
                self.safety_event('whole_body_exit_stopped', lift_cycle=self.lift_cycle.snapshot(),
                                  source_pose=tuple(getattr(self, key, None)
                                                    for key in ('robot_x', 'robot_y', 'robot_yaw')))
                self.publish_experiment_result('GOAL_REACHED,0.00,0.00,0.0')
                if self.switch_map_after_exit:
                    self.begin_exit_map_switch()
                else:
                    self.operation_phase, self.operation_finished = 'FINISHED', True
                    self.publish_status('車体全体の降車・停止を確認：一連動作完了')
            return
        if self.operation_phase == 'EXITING':
            if not self.lift_cycle.can_exit(now, ros_now):
                self.request_motion_stop('LIFT_EXIT_AUTHORIZATION_LOST')
            return
        if self.operation_phase == 'ARRIVAL_HOLD':
            # Keep IMU/door/timeout supervision above, but never advance to exit.
            if not self.lift_cycle.can_exit(now,ros_now):
                self.request_motion_stop('ARRIVAL_HOLD_AUTHORIZATION_LOST')
            return
        if (getattr(self, 'switch_map_before_exit', False)
                and not self.arrival_map_ready and self.lift_cycle.phase == 'READY_EXIT'):
            self.begin_arrival_map()
            return
        next_phase = ('WAIT_REOPEN' if self.lift_cycle.phase == 'READY_EXIT'
                      else self.lift_cycle.phase)
        if self.operation_phase != next_phase:
            self.door_reopen_confirmed_at = None
            self.door_reopen_wait_start_time = None
            self.exit_localization_reset_at = None
            self.exit_costmap_clear_requested_at = None
            self.exit_door_hold_sent = False
            self.exit_path_retry_due = None
            self.operation_phase = next_phase

    def lift_exit_allowed(self):
        map_ready = ((not getattr(self, 'switch_map_before_exit', False)
                 or getattr(self, 'arrival_map_ready', False))
                and (getattr(self,'arrival_exit_mode','auto')=='auto'
                     or (getattr(self,'arrival_exit_mode','auto')=='manual'
                         and getattr(self,'arrival_manual_released',False))))
        if not map_ready:
            return False
        if not getattr(self, 'lift_cycle_enabled', False):
            return True
        now, ros_now = self.lift_times()
        if not self.lift_cycle.can_exit(now, ros_now):
            return False
        if not self.lift_cycle.start_after_body_stop:
            return True
        # Recheck at both exit admission and asynchronous goal submission. A
        # qualified OPEN must not authorize a later queued pre-stop OPEN.
        observed = getattr(self, 'last_door_state_time', None)
        stamps = [getattr(self, 'last_door_'+key+'_stamp', None) for key in ('scan', 'pose')]
        return (self.get_door_state()[1]
                and type(observed) in (float, int) and math.isfinite(observed)
                and self.lift_cycle.stop_confirmed_at < observed <= now
                and now-observed <= self.lift_cycle.freshness
                and all(type(s) in (float, int) and math.isfinite(s)
                        and self.lift_cycle.stop_confirmed_ros < s <= ros_now+.1
                        and ros_now-s <= self.lift_cycle.freshness for s in stamps))

    @motion_locked
    def submit_navigation(self, x, y, mode):
        if mode == 'entry' and getattr(self, 'exiting_yield_enabled', False):
            self.exiting_yield_tick()
        if (mode == 'entry' and getattr(self, 'exiting_yield_enabled', False)
                and not self.exiting_yield_admission_ready()):
            self.publish_status('入室保留：降車者優先の後退・通過確認、または新しいLiDAR観測を待ちます')
            return False
        if getattr(self, 'verify_active_map', False) and not self.exit_departure_map_ready():
            self.publish_status('走行不可：Nav2の現在地図が選択した模擬地図と一致しません')
            return False
        if mode == 'entry' and getattr(self, 'lift_cycle_enabled', False) and not self.lift_start_ready():
            self.safety_event('entry_admission_refused', startup=self.lift_startup_snapshot())
            self.publish_status('乗車不可：今回の起動のIMU・評価・Nav2・停止経路・車体停止を確認中です')
            return False
        if mode == 'force_exit' and not self.lift_exit_allowed():
            self.publish_status('退室不可：今回のIMU停止確認・退出承認・停止確認後の開扉確認が必要です')
            return False
        if (mode == 'force_exit' and getattr(self, 'exit_passage_enabled', False)
                and not self.exit_passage_ready()):
            return False
        if mode=='force_exit' and getattr(self,'arrival_map_ready',False) and not self.arrival_pose_ready():
            self.publish_status('退出目標未送信：到着側の自己位置・開扉・車体停止を再確認中です')
            return False
        return super().submit_navigation(x, y, mode)
