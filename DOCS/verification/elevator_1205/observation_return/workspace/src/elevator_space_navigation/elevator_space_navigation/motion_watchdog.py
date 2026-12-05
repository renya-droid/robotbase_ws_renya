"""Latched stop requests and asynchronous Nav2 ownership."""

from functools import wraps
import json
import math
import threading
import time
from pathlib import Path

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from std_msgs.msg import Bool, String
from .stop_route import StopRoute
from .sweep_stop import SweepStopLink


def motion_locked(method):
    @wraps(method)
    def call(self, *args, **kwargs):
        with self.motion_lock:
            return method(self, *args, **kwargs)
    return call


class MotionWatchdog(SweepStopLink):
    def setup_motion_watchdog(self):
        self.shutdown_requested = False
        self.motion_lock = threading.RLock()
        self.safety_group = MutuallyExclusiveCallbackGroup()
        self.input_group = MutuallyExclusiveCallbackGroup()
        defaults = {'watchdog_period_sec': 0.1, 'watchdog_max_gap_sec': 0.5,
                    'nav_accept_timeout_sec': 3.0, 'cancel_timeout_sec': 3.0,
                    'safety_lock_topic': '/elevator_safety_stop',
                    'stop_latching_enabled': True,
                    'entry_door_check_once': False, 'exit_door_check_once': False,
                    'run_manifest_path': ''}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)
        for name in defaults:
            if name.endswith('_sec') and (not math.isfinite(getattr(self, name))
                                        or getattr(self, name) <= 0):
                raise ValueError(name + ' must be finite and positive')
        if self.watchdog_period_sec >= self.watchdog_max_gap_sec:
            raise ValueError('watchdog_max_gap_sec must exceed watchdog_period_sec')
        if type(self.stop_latching_enabled) is not bool:
            raise ValueError('stop_latching_enabled must be boolean')
        if type(self.entry_door_check_once) is not bool:
            raise ValueError('entry_door_check_once must be boolean')
        if type(self.exit_door_check_once) is not bool:
            raise ValueError('exit_door_check_once must be boolean')
        self.entry_door_open_committed = False
        self.exit_door_open_committed = False
        self.safety_event_pub = self.create_publisher(String, '/elevator_safety_events', 50)
        self.safety_lock_pub = self.create_publisher(Bool, self.safety_lock_topic, 10)
        self.motion_epoch = 0
        self.nav_token = 0
        self.nav_pending = False
        self.nav_request_at = None
        self.nav_active_at = None
        self.nav_goal_uuid = None
        self.nav_terminal = True
        self.cancel_state = 'NONE'
        self.cancel_requested_at = None
        self.stop_reason = None
        self.operator_handoff = False
        self.watchdog_last_at = None
        self.watchdog_interval = None
        self.watchdog_max_interval = 0.
        self.safety_last_log_at = 0.
        self.safety_last_phase = None
        self.safety_event_sequence = 0
        self.door_source_valid = False
        self.stop_route = StopRoute(self)
        self.setup_sweep_link()

    def start_motion_watchdog(self):
        # Startup is passive. An explicit start request owns the lock release;
        # merely opening the tools must neither stop other navigation nor
        # release a persistent lock left by an earlier elevator process.
        self.stop_active = False
        self.operation_finished = False
        self.entry_enabled = False
        self.operation_phase = 'WAIT_START'
        if getattr(self,'run_manifest_path',''):
            manifest=json.loads(Path(self.run_manifest_path).read_text())
            self.safety_event('run_configuration',manifest=manifest)
        self.safety_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.watchdog_timer = self.create_timer(
            self.watchdog_period_sec, self.watchdog_tick,
            callback_group=self.safety_group, clock=self.safety_clock)
        self.publish_status('自動開始待ち：最初のドア閉を確認しています'
                            if getattr(self, 'auto_start_on_closed', False)
                            else '入室開始待ち：② 入室開始で開始します')

    def navigation_unresolved(self):
        return self.nav_pending or self.active_goal_handle is not None or not self.nav_terminal

    def doorway_region(self):
        pose_health = self.input_health()['pose']
        if not pose_health['valid'] or self.robot_x is None:
            return 'UNKNOWN'
        corners = self.robot_footprint_corners(self.robot_x, self.robot_y, self.robot_yaw)
        target = getattr(self, 'exit_map_geometry', None)
        if getattr(self, 'exit_map_switched', False):
            # AMCL now reports destination-map coordinates. Comparing these
            # corners with the departure doorway can invert INSIDE/OUTSIDE
            # for mirrored cabins, preventing the waypoint completion ack.
            if getattr(self, 'switch_map_before_exit', False):
                target = getattr(self, 'arrival_geometry', None)
                requested = getattr(self, 'arrival_pose_request_ros', None)
            else:
                requested = getattr(self, 'exit_map_pose_requested_ros', None)
            stamp = pose_health.get('stamp_sec')
            if requested is None or stamp is None or stamp <= requested:
                return 'UNKNOWN'
            if not target:
                # Legacy fixed-pose handoffs have no destination door frame.
                # Preserve the verified whole-body departure exit only while
                # the cabin handoff remains stopped; never compare map frames.
                return ('OUTSIDE' if getattr(self, 'exit_departure_outside_verified', False)
                        and getattr(self, 'operation_finished', False) and not self.navigation_unresolved()
                        else 'UNKNOWN')
            from .arrival_geometry import frame
            cx, cy, angle = frame(target)
            sign = target['elevator_inside_sign']
            nx, ny = -math.sin(angle)*sign, math.cos(angle)*sign
            depths = [(x-cx)*nx+(y-cy)*ny for x,y in corners]
        else:
            depths = [self.world_to_elevator_local(x, y)[1] for x, y in corners]
        if max(depths) < -0.05:
            return 'OUTSIDE'
        if min(depths) > 0.05:
            return 'INSIDE'
        return 'STRADDLING'

    def safety_snapshot(self):
        return {'stop_latched': (self.stop_active or getattr(self, 'preboard_data_waiting', False))
                and self.stop_latching_enabled
                and not self.operator_handoff,
                'operator_handoff': self.operator_handoff,
                'stop_latching_enabled': self.stop_latching_enabled,
                'cancel_in_progress': self.stop_active and not self.stop_latching_enabled,
                'reason': self.stop_reason,
                'session_id': self.sweep_owner_id, 'shutdown_requested': self.shutdown_requested,
                'inputs': self.input_health(), 'door_source_valid': self.door_source_valid,
                'door': self.door_raw_state, 'doorway_region': self.doorway_region(),
                'entry_door_check_once': self.entry_door_check_once,
                'entry_door_open_committed': self.entry_door_open_committed,
                'exit_door_check_once': self.exit_door_check_once,
                'exit_door_open_committed': self.exit_door_open_committed,
                'nav_pending': self.nav_pending, 'nav_terminal': self.nav_terminal,
                'cancel_state': self.cancel_state,
                'watchdog_period_sec': self.watchdog_period_sec,
                'watchdog_interval_sec': self.watchdog_interval,
                'watchdog_max_interval_sec': self.watchdog_max_interval,
                'stop_route': self.stop_route.snapshot(),
                'arrival_wait_reasons': getattr(self,'arrival_wait_reasons',[]),
                'tf': getattr(self,'arrival_tf_health',{'state':'NOT_CHECKED'}),
                'amcl_covariance_xy_yaw':getattr(self,'last_pose_covariance',None),
                'odom': {'receipt_age_sec': None if getattr(self,'lift_body_received',None) is None else max(0.,time.monotonic()-self.lift_body_received),
                         'stamp_ros': getattr(self,'lift_body_stamp',None)},
                'imu': {'state':getattr(getattr(self,'lift_imu_readiness',None),'state',None),
                        'receipt_age_sec':None if getattr(getattr(self,'lift_imu_readiness',None),'received',None) is None else max(0.,time.monotonic()-self.lift_imu_readiness.received)},
                'sweep_monitor': self.sweep_snapshot(),
                'physical_stop_verified': False}

    def safety_event(self, event, **details):
        self.safety_event_sequence += 1
        payload = {'sequence': self.safety_event_sequence, 'event': event,
                   'stamp_ros':self.get_clock().now().nanoseconds/1e9,
                   'stamp_unix':time.time(), 'run_manifest_path':getattr(self,'run_manifest_path',''),
                   'status_reason':getattr(self,'last_status_text',''),
                   'steady_time_sec': time.monotonic(), 'phase': self.operation_phase,
                   'nav_token': self.nav_token, **self.safety_snapshot(), **details}
        text = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        self.safety_event_pub.publish(String(data=text))
        self.get_logger().info('SAFETY ' + text)

    def emit_stop(self):
        if not self.stop_latching_enabled or self.operator_handoff:
            return
        # Equal-priority zero input passes our own 254 lock; /stop at 255 wins.
        self.safety_lock_pub.publish(Bool(data=True))
        self.cmd_vel_pub.publish(Twist())

    @motion_locked
    def request_motion_stop(self, reason='MANUAL_STOP'):
        if self.operator_handoff:
            # A new stop request takes control back from the operator.
            self.operator_handoff = False
            self.stop_active = False
        # A cancel also disarms a not-yet-started automatic run.
        if (getattr(self, 'auto_start_on_closed', False)
                or getattr(self, 'waypoint_cycle_armed', False)):
            self.auto_start_consumed = True
            self.waypoint_cycle_armed = False
        if not self.stop_active:
            self.entry_door_open_committed = False
            self.exit_door_open_committed = False
            self.motion_epoch += 1  # invalidate every old planner callback
            self.stop_active = True
            self.stop_reason = reason
            self.entry_enabled = False
            self.operation_finished = True
            self.path_checking = False
            self.operation_phase = ('STOPPING' if self.navigation_unresolved() else
                                    'STOP_LATCHED' if self.stop_latching_enabled else 'CANCELED')
            self.publish_status(('安全停止要求を保持：' if self.stop_latching_enabled else '入室処理を中断：')
                                + reason + '（実停止は未確認）')
            code = ('NG_MANUAL_STOP' if reason == 'MANUAL_STOP' else
                    'NG_TIMEOUT' if reason in ('NAV_ACCEPT_TIMEOUT', 'NAV_RESULT_TIMEOUT') else
                    'NG_NAV_REJECTED' if reason == 'NAV_REJECTED' else
                    'NG_NAV_FAILED' if reason.startswith('NAV_TERMINAL_FAILURE') else
                    'NG_SAFETY_STOP')
            self.publish_experiment_result(code + ',0.00,0.00,0.0')
            self.safety_event('stop_requested')
            self.sweep_publish_context()
        self.emit_stop()
        self.request_nav_cancel()
        self.finish_non_latched_cancel()

    def finish_non_latched_cancel(self):
        if (self.stop_latching_enabled or not self.stop_active or self.navigation_unresolved()):
            return
        self.stop_active = False
        self.goal_sent = False
        self.cancel_state = 'NONE'
        self.cancel_requested_at = None
        self.operation_phase = 'CANCELED'
        self.publish_status('入室処理を中断しました：' + str(self.stop_reason)
                            + '。解除操作は不要です。再開する場合は② 入室開始を押してください')

    def request_nav_cancel(self):
        if self.active_goal_handle is None or self.cancel_state != 'NONE':
            return
        self.cancel_state = 'REQUESTED'
        self.cancel_requested_at = time.monotonic()
        self.safety_event('cancel_requested')
        try:
            future = self.active_goal_handle.cancel_goal_async()
            future.add_done_callback(lambda f, token=self.nav_token: self.cancel_response(f, token))
        except Exception as exc:
            self.cancel_state = 'EXCEPTION'
            self.operation_phase = 'CANCEL_FAILED'
            self.safety_event('cancel_exception', error=str(exc))

    @motion_locked
    def cancel_response(self, future, token):
        if token != self.nav_token:
            return
        try:
            response = future.result()
            ids = [bytes(item.goal_id.uuid) for item in response.goals_canceling]
            matched = self.nav_goal_uuid in ids
            accepted = response.return_code == 0 and matched
            self.cancel_state = 'ACCEPTED' if accepted else 'REJECTED'
            if not accepted and self.navigation_unresolved():
                self.operation_phase = 'CANCEL_FAILED'
            self.safety_event('cancel_response', return_code=response.return_code,
                              matching_goal=matched)
        except Exception as exc:
            self.cancel_state = 'EXCEPTION'
            if self.navigation_unresolved():
                self.operation_phase = 'CANCEL_FAILED'
            self.safety_event('cancel_exception', error=str(exc))

    @motion_locked
    def watchdog_tick(self):
        now = time.monotonic()
        self.stop_route.poll()
        interval = None if self.watchdog_last_at is None else now - self.watchdog_last_at
        self.watchdog_last_at = now
        self.watchdog_interval = interval
        if interval is not None:
            self.watchdog_max_interval = max(self.watchdog_max_interval, interval)
        if getattr(self, 'exiting_yield_enabled', False):
            try:
                self.exiting_yield_tick()
            except Exception as exc:
                self.request_motion_stop('YIELD_MONITOR_EXCEPTION ' + str(exc))
        moving = self.navigation_unresolved() or self.goal_sent or self.path_checking
        if moving and not self.stop_active:
            health = self.input_health()
            invalid = [name + ':' + item['state'] for name, item in health.items() if not item['valid']]
            if not self.stop_route.verified:
                self.request_motion_stop('STOP_ROUTE_UNVERIFIED ' + self.stop_route.reason)
            elif invalid:
                self.request_motion_stop('INPUT_INVALID ' + ' '.join(invalid))
            elif interval is not None and interval > self.watchdog_max_gap_sec:
                self.request_motion_stop('WATCHDOG_DELAY')
            elif (self.operation_phase == 'BANK_RETURNING'
                  and not self.bank_return_point_outside(self.robot_x,self.robot_y)):
                self.request_motion_stop('BANK_RETURN_LEFT_OUTSIDE')
            elif (getattr(self, 'bank_enabled', False) and self.operation_phase in ('BANK_APPROACH','BANK_YIELDING')
                  and max(self.world_to_elevator_local(x,y)[1] for x,y in self.robot_footprint_corners(self.robot_x,self.robot_y,self.robot_yaw)) >= -.3):
                self.request_motion_stop('BANK_APPROACH_LEFT_OUTSIDE')
            elif (getattr(self, 'bank_enabled', False) and self.operation_phase in ('BANK_APPROACH','BANK_YIELDING')
                  and (not self.door_source_valid or self.last_door_state_time is None
                       or now-self.last_door_state_time > self.door_state_stale_sec)):
                self.request_motion_stop('BANK_DOOR_OBSERVATION_LOST')
            elif (getattr(self, 'bank_enabled', False) and self.operation_phase=='BANK_APPROACH'
                  and getattr(self,'bank_dynamic_doorway_occupied',lambda:False)()):
                self.bank_pause_approach()
            elif (self.use_door_open_check
                  and not (getattr(self, 'exiting_yield_stage', '') == 'BACKING'
                           and self.operation_phase == 'YIELD_BACKING')
                  and not (getattr(self, 'bank_enabled', False)
                           and self.operation_phase in ('BANK_APPROACH','BANK_YIELDING','BANK_RETURNING'))
                  and not (self.operation_phase=='ENTERING' and self.entry_enabled
                           and not getattr(self, 'post_entry_driving', False)
                           and self.doorway_region()=='INSIDE')
                  and not (self.entry_door_open_committed
                           and self.operation_phase == 'ENTERING')
                  and not (self.exit_door_open_committed
                           and self.operation_phase == 'EXITING')
                  and not self.get_door_state()[1]):
                self.request_motion_stop('DOOR_NOT_CONFIRMED_OPEN')
            elif self.nav_pending and now - self.nav_request_at > self.nav_accept_timeout_sec:
                self.request_motion_stop('NAV_ACCEPT_TIMEOUT')
            elif self.nav_active_at is not None and now - self.nav_active_at > self.goal_timeout_sec:
                self.request_motion_stop('NAV_RESULT_TIMEOUT')
        self.sweep_watchdog()
        if getattr(self,'bank_stage','') in ('YIELD_CANCEL','YIELD_WAIT') and not self.stop_active:
            self.emit_stop();self.request_nav_cancel()
        if self.stop_active:
            self.emit_stop()
            self.request_nav_cancel()
            deadline = self.cancel_requested_at if self.cancel_requested_at is not None else self.nav_request_at
            if (self.navigation_unresolved() and deadline is not None
                    and now - deadline > self.cancel_timeout_sec
                    and self.operation_phase not in ('CANCEL_TIMEOUT', 'CANCEL_FAILED')):
                self.operation_phase = 'CANCEL_TIMEOUT'
                self.safety_event('cancel_terminal_timeout')
            self.finish_non_latched_cancel()
        if self.operation_phase != self.safety_last_phase:
            previous = self.safety_last_phase
            self.safety_last_phase = self.operation_phase
            self.safety_event('phase_transition', previous_phase=previous)
        if now - self.safety_last_log_at >= 1.:
            self.safety_last_log_at = now
            self.safety_event('watchdog_sample')

    @motion_locked
    def reset_safety_stop(self):
        self.stop_route.poll()
        if (self.operator_handoff or getattr(self,'exit_map_requires_restart',False) or self.shutdown_requested
                or (getattr(self, 'lift_cycle_enabled', False) and not self.lift_start_ready())
                or not self.stop_route.verified or self.navigation_unresolved() or not self.inputs_valid()
                or not self.get_door_state()[1] or self.doorway_region() != 'OUTSIDE'):
            self.safety_event('reset_refused')
            self.publish_status('停止解除不可：地図変更後は再起動が必要です。mux・Nav2終端・入力・開扉・車体全体がドア外であることも確認してください')
            return False
        self.stop_active = False
        self.stop_reason = None
        self.cancel_state = 'NONE'
        self.cancel_requested_at = None
        self.goal_sent = False
        self.operation_phase = 'FINISHED'
        self.safety_lock_pub.publish(Bool(data=False))
        self.safety_event('stop_released_by_operator')
        self.publish_status('安全停止を解除しました。開始要求を待ちます（実停止・外部Nav2目標は利用者が確認）')
        return True

    @motion_locked
    def handoff_to_operator(self):
        """Release the elevator mux lock only after an explicit operator request."""
        self.stop_route.poll()
        foreign_goals = getattr(self, 'lift_foreign_active_ids', set())
        if (not self.stop_latching_enabled
                or not (self.stop_active or getattr(self, 'preboard_data_waiting', False))
                or self.operator_handoff or self.shutdown_requested
                or self.navigation_unresolved() or self.goal_sent or self.path_checking
                or not self.stop_route.verified
                or (getattr(self, 'lift_cycle_enabled', False)
                    and (not getattr(self, 'lift_nav_status_seen', False) or foreign_goals))):
            self.safety_event('operator_handoff_refused')
            self.publish_status('キー操作への切替不可：Nav2終端・停止経路・他の走行目標を確認してください')
            return False
        if not self.stop_active:
            self.request_motion_stop('OPERATOR_TAKEOVER')
        self.preboard_data_waiting = False
        self.preboard_data_wait_reasons = []
        # Keep stop_active set so no elevator callback can start another goal.
        # Only the dedicated mux lock and zero-velocity stream are released.
        self.operator_handoff = True
        self.operation_phase = 'OPERATOR_HANDOFF'
        self.safety_lock_pub.publish(Bool(data=False))
        self.safety_event('operator_handoff')
        self.publish_status('自動入退室を終了し、キー操作へ切り替えました。再開には制御ノードを再起動してください')
        return True

    @motion_locked
    def submit_navigation(self, x, y, mode):
        self.stop_route.poll()
        if mode == 'entry_adjust' and not getattr(self, 'post_entry_admission', lambda *_: False)(x, y):
            self.safety_event('nav_admission_refused', reason='POST_ENTRY_NOT_AUTHORIZED', x=x, y=y, mode=mode)
            return False
        if getattr(self, 'preboard_data_waiting', False):
            self.safety_event('nav_admission_refused', reason='PREBOARD_DATA_WAIT', x=x, y=y, mode=mode)
            return False
        if self.operation_phase in ('WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN'):
            self.safety_event('nav_admission_refused', reason='BOARDING_SKIPPED', x=x, y=y, mode=mode)
            return False
        if (getattr(self, 'dynamic_controller_profile', False) and mode in ('entry', 'force_exit', 'entry_retreat', 'entry_adjust')
                and (self.costmap_profile_state != 'entry' or self.costmap_profile_request is not None
                     or not self.costmap_profile_success)):
            self.safety_event('nav_admission_refused', reason='ELEVATOR_NAV_PROFILE_NOT_READY', x=x, y=y, mode=mode)
            return False
        bank_approach = (mode == 'bank_approach' and getattr(self, 'bank_enabled', False))
        approach_authorized = (bank_approach and getattr(self, 'bank_stage', '') == 'APPROACH'
                               and getattr(self, 'bank_approach_authorized', lambda *_: False)(x, y))
        if bank_approach and not approach_authorized:
            self.safety_event('nav_admission_refused', reason='BANK_APPROACH_NOT_AUTHORIZED', x=x, y=y, mode=mode)
            return False
        returning = mode == 'bank_return'
        if returning and not getattr(self, 'bank_return_authorized', lambda *_: False)(x, y):
            self.safety_event('nav_admission_refused', reason='BANK_RETURN_NOT_AUTHORIZED', x=x, y=y, mode=mode)
            return False
        if (self.shutdown_requested or not self.stop_route.verified or self.stop_active or self.operation_finished or self.navigation_unresolved()
                or not self.inputs_valid()
                or (self.use_door_open_check and not self.get_door_state()[1]
                    and not (approach_authorized or returning))):
            self.safety_event('nav_admission_refused',reason='OWNER_STOP_ROUTE_INPUT_OR_DOOR_GATE',x=x,y=y,mode=mode)
            return False
        if not self.sweep_admission_ready():
            self.publish_status('追加監視の準備待ち：新しい目標は送信しません')
            return False
        if not self.nav_client.server_is_ready():
            self.safety_event('nav_admission_refused',reason='NAV_SERVER_UNAVAILABLE',x=x,y=y,mode=mode)
            return False
        # Only an authorized bank approach can reuse the initial opening.
        # Entry and exit goals still require a fresh confirmed OPEN.
        self.entry_door_open_committed = (
            self.entry_door_check_once and self.use_door_open_check and mode == 'entry')
        self.exit_door_open_committed = (
            self.exit_door_check_once and self.use_door_open_check and mode == 'force_exit')
        self.nav_token += 1
        token = self.nav_token
        self.nav_pending = True
        self.nav_terminal = False
        self.nav_request_at = time.monotonic()
        self.nav_active_at = None
        self.nav_goal_uuid = None
        self.cancel_state = 'NONE'
        self.cancel_requested_at = None
        self.goal_sent = True
        if returning:
            self.bank_stage = 'RETURNING'
            self.operation_phase = 'BANK_RETURNING'
        else:
            self.operation_phase = 'EXITING' if mode in ('force_exit', 'entry_retreat') else 'ENTERING'
        goal = NavigateToPose.Goal()
        goal.pose = self.create_goal_pose(x, y)
        self.sweep_navigation_begin(goal.pose)
        self.navigation_goal_pub.publish(goal.pose)
        try:
            q=goal.pose.pose.orientation
            self.safety_event('nav_requested', x=x, y=y, mode=mode,frame_id=goal.pose.header.frame_id,
                              yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            future = self.nav_client.send_goal_async(goal)
            future.add_done_callback(lambda f: self.accept_navigation(f, x, y, mode, token))
        except Exception as exc:
            # A transport exception does not prove that the server saw no goal.
            self.request_motion_stop('NAV_SEND_EXCEPTION ' + str(exc))
            return False
        return True

    @motion_locked
    def accept_navigation(self, future, x, y, mode, token):
        if token != self.nav_token:
            return
        try:
            handle = future.result()
            self.nav_pending = False
            if not handle.accepted:
                self.nav_terminal = True
                self.goal_sent = False
                self.safety_event('nav_rejected')
                self.request_motion_stop('NAV_REJECTED')
                self.operation_phase = 'STOP_LATCHED' if self.stop_latching_enabled else 'CANCELED'
                return
            self.active_goal_handle = handle
            self.nav_goal_uuid = bytes(handle.goal_id.uuid)
            self.nav_active_at = time.monotonic()
            self.goal_start_time = self.get_clock().now().nanoseconds / 1e9
            self.safety_event('nav_accepted',goal_uuid=self.nav_goal_uuid.hex())
            self.sweep_publish_context()
            handle.get_result_async().add_done_callback(
                lambda f: self.nav_result_callback(f, x, y, mode, token=token))
            if self.stop_active or getattr(self,'bank_stage','')=='YIELD_CANCEL':
                self.request_nav_cancel()
        except Exception as exc:
            self.request_motion_stop('NAV_RESPONSE_EXCEPTION ' + str(exc))

    def consume_navigation_result(self, future, token):
        if token is not None and token != self.nav_token:
            return None
        try:
            result = future.result()
            status = result.status
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                              GoalStatus.STATUS_ABORTED):
                raise ValueError('nonterminal Nav2 result: ' + str(status))
        except Exception as exc:
            self.request_motion_stop('NAV_RESULT_EXCEPTION ' + str(exc))
            return None
        self.nav_pending = False
        self.nav_terminal = True
        self.active_goal_handle = None
        self.entry_door_open_committed = False
        self.exit_door_open_committed = False
        self.nav_active_at = None
        self.goal_sent = False
        detail=getattr(result,'result',None)
        self.safety_event('nav_terminal_result', result_status=status,
                          error_code=getattr(detail,'error_code',None),error_msg=getattr(detail,'error_msg',None))
        if self.stop_active:
            self.operation_phase = 'STOP_LATCHED'
            self.finish_non_latched_cancel()
            return None
        own_bank_cancel=(getattr(self,'bank_stage','')=='YIELD_CANCEL'
                         and self.operation_phase=='BANK_YIELDING'
                         and self.cancel_state in ('REQUESTED','ACCEPTED')
                         and status==GoalStatus.STATUS_CANCELED)
        if status != GoalStatus.STATUS_SUCCEEDED and not own_bank_cancel:
            if (status == GoalStatus.STATUS_ABORTED and self.operation_phase == 'ENTERING'
                    and getattr(self, 'on_entry_navigation_failure', None)):
                try:
                    if self.on_entry_navigation_failure(status):
                        return None
                except Exception as exc:
                    self.safety_event('entry_retreat_exception', error=str(exc))
                    self.request_motion_stop('ENTRY_RETREAT_EXCEPTION ' + str(exc))
                    return None
            self.request_motion_stop('NAV_TERMINAL_FAILURE ' + str(status))
            return None
        return result
