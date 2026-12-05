"""Return to the saved observation pose without crossing the selected door."""
import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose

from .motion_watchdog import motion_locked


class BankObservationReturn:
    def setup_bank_observation_return(self):
        self.declare_parameter('bank_return_to_observation_enabled', False)
        self.bank_return_to_observation_enabled = self.get_parameter(
            'bank_return_to_observation_enabled').value
        if type(self.bank_return_to_observation_enabled) is not bool:
            raise ValueError('bank_return_to_observation_enabled must be boolean')
        self.bank_observation_pose = None
        self.bank_return_plan = None
        self.bank_return_retry_at = 0.
        self.bank_observation_returns = 0

    def bank_reset_for_waypoint(self):
        if self.bank_return_plan is not None:
            self.bank_defer_return(self.bank_return_plan, 'NEW_WAYPOINT', cancel=True)
        self.bank_observation_pose = None
        self.bank_observation_returns = 0
        self.bank_selected = self.bank_selector.selected = None
        self.bank_approach_open_confirmed = False
        self.bank_arrival_waypoint_file = ''
        self.bank_stage = 'WAIT_WAYPOINT'

    def bank_capture_observation_pose(self):
        if self.bank_observation_pose is not None:
            return True
        pose = (self.robot_x, self.robot_y, self.robot_yaw)
        if (not self.inputs_valid() or not self.lift_body_stopped(*self.lift_times())
                or not all(type(v) in (float,int) and math.isfinite(v) for v in pose)):
            return False
        self.bank_observation_pose = pose
        self.safety_event('bank_observation_pose_saved', pose=pose)
        return True

    def bank_return_from_door_if_needed(self):
        yield_stage = getattr(self, 'exiting_yield_stage', 'IDLE')
        waiting_after_yield = (yield_stage == 'WAIT_CLEAR'
                                and self.operation_phase == 'YIELD_WAIT_CLEAR')
        if (self.bank_stage != 'READY_TO_BOARD' or self.navigation_unresolved()
                or not (self.entry_enabled or getattr(self, 'waypoint_cycle_armed', False))
                or self.operation_phase not in ('WAIT_START', 'WAIT_INITIAL_OPEN',
                                                'WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN',
                                                'YIELD_WAIT_CLEAR')
                or (yield_stage != 'IDLE' and not waiting_after_yield)
                or getattr(self, 'preboard_data_waiting', False)):
            return False
        _, _, closed, _ = self.get_door_state()
        skipped = self.operation_phase in ('WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN')
        if not (skipped or closed):
            return False
        if self.doorway_region() != 'OUTSIDE' or self.bank_observation_pose is None:
            self.request_motion_stop('BANK_OBSERVATION_RETURN_NOT_OUTSIDE_OR_POSE_MISSING')
            return True
        if self.operation_phase != 'WAIT_SKIP_OPEN' and not closed:
            self.bank_selector.block_until_closed(self.bank_selected)
        if waiting_after_yield:
            self.reset_exiting_yield()
        self.motion_epoch += 1
        self.path_checking = False
        self.lift_pending_entry = None
        self.entry_enabled = False
        self.bank_stage = 'RETURN_WAIT'
        self.operation_phase = 'BANK_RETURN_WAIT'
        self.bank_return_retry_at = 0.
        self.stop_progress_repeat()
        reason = self.boarding_skip_reason if skipped else 'DOOR_CLOSED_BEFORE_ENTRY'
        self.safety_event('bank_observation_return_begin', selected_id=self.bank_selected,
                          reason=reason, target=self.bank_observation_pose)
        self.publish_status('入室見送り：元の観測位置までの経路を確認しています')
        return True

    def bank_return_point_outside(self, x, y):
        if not all(type(v) in (float,int) and math.isfinite(v) for v in (x, y)):
            return False
        radius = math.hypot(max(self.robot_front_length, self.robot_rear_length),
                            max(self.robot_left_width, self.robot_right_width))
        return self.world_to_elevator_local(x, y)[1] < -.3-radius

    def bank_return_ready(self):
        return (self.bank_stage == 'RETURN_WAIT' and self.operation_phase == 'BANK_RETURN_WAIT'
                and self.bank_observation_pose is not None
                and not (self.stop_active or self.shutdown_requested or self.operation_finished
                         or self.entry_enabled or self.navigation_unresolved()
                         or self.lift_foreign_active_ids)
                and self.stop_route.verified and self.inputs_valid()
                and self.departure_map_ready() and self.doorway_region() == 'OUTSIDE'
                and self.lift_body_stopped(*self.lift_times())
                and self.bank_return_point_outside(self.robot_x, self.robot_y)
                and self.bank_return_point_outside(*self.bank_observation_pose[:2]))

    def bank_return_authorized(self, x, y):
        attempt = getattr(self, 'bank_return_plan', None)
        return (attempt is not None and attempt.get('approved', False)
                and attempt['epoch'] == self.motion_epoch
                and time.monotonic() < attempt['deadline'] and self.bank_return_ready()
                and (x, y) == self.bank_observation_pose[:2])

    def bank_return_tick(self):
        if self.bank_stage == 'RETURN_STOP' and self.operation_phase == 'BANK_RETURN_STOP':
            if not self.inputs_valid() or self.doorway_region() != 'OUTSIDE':
                self.request_motion_stop('BANK_RETURN_STOP_INPUT_OR_OUTSIDE_LOST')
            elif time.monotonic() - self.bank_return_arrived_at > self.goal_timeout_sec:
                self.request_motion_stop('BANK_RETURN_BODY_STOP_TIMEOUT')
            elif self.lift_body_stopped(*self.lift_times()):
                if self.bank_at_observation_pose():
                    self.bank_finish_observation_return()
                else:
                    self.request_motion_stop('BANK_RETURN_POSE_MISMATCH')
            return
        if self.bank_stage != 'RETURN_WAIT' or self.operation_phase != 'BANK_RETURN_WAIT':
            return
        now = time.monotonic()
        self.stop_route.poll()
        attempt = self.bank_return_plan
        if attempt is not None:
            if now >= attempt['deadline']:
                self.bank_defer_return(attempt, 'PLAN_TIMEOUT', cancel=True)
            return
        if now < self.bank_return_retry_at or not self.bank_return_ready():
            return
        if not self.request_costmap_profile('normal') or not self.path_client.server_is_ready():
            return
        x, y, yaw = self.bank_observation_pose
        self.manual_goal_yaw = yaw
        request = ComputePathToPose.Goal()
        request.goal = self.create_goal_pose(x, y)
        request.use_start = False
        attempt = dict(epoch=self.motion_epoch, deadline=now+self.nav_accept_timeout_sec, handle=None)
        self.bank_return_plan = attempt
        try:
            future = self.path_client.send_goal_async(request)
            future.add_done_callback(lambda f: self.bank_return_path_accepted(f, attempt))
        except Exception:
            self.bank_defer_return(attempt, 'PLAN_REQUEST_FAILED')

    def bank_defer_return(self, attempt, reason, *, cancel=False):
        if self.bank_return_plan is not attempt:
            return
        self.bank_return_plan = None
        self.manual_goal_yaw = None
        self.bank_return_retry_at = time.monotonic()+1.
        if cancel and attempt['handle'] is not None:
            self.bank_cancel_planner(attempt['handle'])
        if not self.stop_active:
            self.safety_event('bank_observation_return_wait', reason=reason)
            self.publish_status('元の観測位置へ戻る経路が安全になるまで待ちます')

    def bank_cancel_planner(self, handle):
        try:
            handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warn(f'観測位置への経路生成を取り消せませんでした: {exc}')

    @motion_locked
    def bank_return_path_accepted(self, future, attempt):
        try:
            handle = future.result()
            if not handle.accepted:
                self.bank_defer_return(attempt, 'PLAN_REJECTED')
                return
            if self.bank_return_plan is not attempt:
                self.bank_cancel_planner(handle)
                return
            attempt['handle'] = handle
            if attempt['epoch'] != self.motion_epoch or not self.bank_return_ready():
                self.bank_defer_return(attempt, 'PLAN_ADMISSION_CHANGED', cancel=True)
                return
            handle.get_result_async().add_done_callback(lambda f: self.bank_return_path_result(f, attempt))
        except Exception:
            self.bank_defer_return(attempt, 'PLAN_RESPONSE_FAILED', cancel=True)

    @motion_locked
    def bank_return_path_result(self, future, attempt):
        if self.bank_return_plan is not attempt:
            return
        if (attempt['epoch'] != self.motion_epoch or time.monotonic() >= attempt['deadline']
                or not self.bank_return_ready()):
            self.bank_defer_return(attempt, 'PLAN_ADMISSION_CHANGED')
            return
        try:
            result = future.result()
            path = result.result.path
            x, y, _ = self.bank_observation_pose
            if (result.status != GoalStatus.STATUS_SUCCEEDED or path.header.frame_id != 'map'
                    or not 0 < len(path.poses) <= 10000):
                self.bank_defer_return(attempt, 'NO_OUTSIDE_PLAN')
                return
            points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            if (math.dist(points[0], (self.robot_x,self.robot_y)) > .35
                    or math.dist(points[-1], (x,y)) > .35
                    or not all(self.bank_return_point_outside(*point) for point in points)):
                self.bank_defer_return(attempt, 'NO_OUTSIDE_PLAN')
                return
            attempt['approved'] = True
            if not self.submit_navigation(x, y, 'bank_return'):
                self.bank_defer_return(attempt, 'RETURN_ADMISSION_CHANGED')
                return
        except Exception as exc:
            self.bank_defer_return(attempt, 'PLAN_RESULT_FAILED')
            if self.navigation_unresolved():
                self.request_motion_stop(f'BANK_RETURN_RESULT_EXCEPTION {exc}')
            return
        self.bank_return_plan = None
        if self.bank_stage == 'RETURNING' and not self.stop_active:
            self.current_goal_x, self.current_goal_y = x, y
            self.publish_status('入室見送り：元の観測位置へ戻っています')

    def bank_at_observation_pose(self):
        x, y, yaw = self.bank_observation_pose
        yaw_error = math.atan2(math.sin(self.robot_yaw-yaw), math.cos(self.robot_yaw-yaw))
        return (self.doorway_region() == 'OUTSIDE'
                and math.hypot(self.robot_x-x,self.robot_y-y) <= .35 and abs(yaw_error) <= .35)

    def bank_observation_return_result(self, result):
        error = getattr(getattr(result, 'result', None), 'error_code', 0)
        if error or not self.bank_at_observation_pose():
            self.request_motion_stop('BANK_RETURN_POSE_MISMATCH')
            return
        self.bank_stage = 'RETURN_STOP'
        self.operation_phase = 'BANK_RETURN_STOP'
        self.bank_return_arrived_at = time.monotonic()
        self.reset_lift_body_quiet()
        self.publish_status('観測位置へ到達：車体停止を確認中')

    def bank_finish_observation_return(self):
        previous = self.bank_selected
        self.bank_selected = self.bank_selector.selected = None
        self.bank_approach_open_confirmed = False
        self.bank_arrival_waypoint_file = ''
        self.waypoint_cycle_armed = True
        self.waypoint_cycle_closed_seen = False
        self.auto_start_consumed = False
        self.current_goal_x = self.current_goal_y = self.manual_goal_yaw = None
        self.door_source_valid = self.door_confirmed_open = self.door_confirmed_closed = False
        self.door_raw_state = 'UNKNOWN'
        self.last_door_state_time = None
        self.bank_started = time.monotonic()
        self.bank_observation_returns += 1
        self.bank_stage = self.operation_phase = 'WAIT_ARRIVAL'
        self.clear_candidate_evaluation('BANK_OBSERVATION_RETURNED')
        self.safety_event('bank_observation_returned', previous_cabin=previous,
                          count=self.bank_observation_returns, pose=self.bank_observation_pose)
        self.publish_status('元の観測位置へ戻りました：各号機の開扉を確認しています')
