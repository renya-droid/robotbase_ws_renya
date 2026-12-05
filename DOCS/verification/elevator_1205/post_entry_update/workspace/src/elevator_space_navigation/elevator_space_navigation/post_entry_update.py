"""One optional cabin reposition after entry, before arming the lift journey."""
import math

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose

from .motion_watchdog import motion_locked
from .observation import ScanEvidence


class PostEntryUpdate:
    def setup_post_entry_update(self):
        defaults = dict(post_entry_update_enabled=False, post_entry_update_window_sec=3.,
                        post_entry_update_min_distance_m=.3, post_entry_update_max_distance_m=.6,
                        post_entry_update_min_score_gain=.5)
        for key, default in defaults.items():
            self.declare_parameter(key, default)
            setattr(self, key, self.get_parameter(key).value)
        if type(self.post_entry_update_enabled) is not bool:
            raise ValueError('post_entry_update_enabled must be boolean')
        for key in list(defaults)[1:]:
            value = getattr(self, key)
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError(key + ' must be finite and positive')
        if self.post_entry_update_min_distance_m >= self.post_entry_update_max_distance_m:
            raise ValueError('post-entry minimum distance must be below maximum')
        if self.post_entry_update_enabled and not self.lift_cycle_enabled:
            raise ValueError('post-entry update requires lift/IMU monitoring')
        self.reset_post_entry_update()

    def reset_post_entry_update(self):
        self.post_entry_pending = False
        self.post_entry_driving = False
        self.post_entry_candidate = None
        self.post_entry_generation = getattr(self, 'post_entry_generation', 0) + 1
        self.post_entry_reason = 'NOT_ENTERED'

    def post_entry_arrived(self, mode, x, y):
        if not getattr(self, 'post_entry_update_enabled', False):
            return
        if mode == 'entry_adjust':
            self.post_entry_driving = False
            self.post_entry_reason = 'UPDATED'
            self.safety_event('post_entry_update_completed', x=x, y=y)
        elif mode == 'entry':
            self.post_entry_pending = not bool(getattr(self, 'entry_fixed_local_pose', []))
            self.post_entry_previous_goal = (x, y)
            self.post_entry_arrival_at, self.post_entry_arrival_ros = self.lift_times()
            self.post_entry_candidate = None
            self.post_entry_generation += 1
            self.post_entry_reason = 'WAIT_NEW_OBSERVATION' if self.post_entry_pending else 'FIXED_POSE'

    def post_entry_update_pending(self):
        return getattr(self, 'post_entry_pending', False)

    def finish_post_entry_update(self, reason):
        self.post_entry_pending = False
        self.post_entry_candidate = None
        self.post_entry_generation += 1
        self.path_checking = False
        self.post_entry_reason = reason
        self.safety_event('post_entry_update_skipped', reason=reason)

    def post_entry_ready(self):
        now, ros = self.lift_times()
        health = self.input_health()
        door_stamps = [getattr(self, 'last_door_'+key+'_stamp', None) for key in ('scan','pose')]
        return (not self.stop_active and not self.shutdown_requested
                and self.entry_enabled and not self.operation_finished
                and self.operation_phase == 'WAIT_BOARD_STOP'
                and not self.navigation_unresolved() and not self.lift_cycle.active
                and not self.lift_foreign_active_ids and self.stop_route.verified
                and self.inputs_valid() and self.elevator_geometry_valid
                and self.doorway_region() == 'INSIDE' and self.get_door_state()[1]
                and all(type(s) in (float,int) and math.isfinite(s)
                        and self.post_entry_arrival_ros < s <= ros+.1
                        for s in door_stamps)
                and self.lift_body_stopped(now, ros) and self.lift_imu_readiness.ready(now, ros)
                and self.lift_imu_readiness.stamp > self.post_entry_arrival_ros
                and all(health[k].get('stamp_sec', 0) > self.post_entry_arrival_ros
                        for k in ('scan', 'pose'))
                and self.nav_client.server_is_ready() and self.sweep_admission_ready()
                and self.costmap_profile_state == 'entry' and self.costmap_profile_success
                and self.costmap_profile_request is None
                and (not getattr(self, 'verify_active_map', False) or self.exit_departure_map_ready()))

    def post_entry_observation(self):
        obstacles, shadows = self.get_dynamic_obstacles()
        scan = self.candidate_scan_msg
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if stamp <= self.post_entry_arrival_ros:
            raise ValueError('PRE_ENTRY_SCAN')
        origin = ((self.scan_origin_x, self.scan_origin_y, self.scan_origin_yaw)
                  if self.observation_guard_enabled else (self.robot_x, self.robot_y, self.robot_yaw))
        evidence = ScanEvidence(scan, origin, min_valid=1, min_fraction=0.)
        return obstacles, shadows, evidence, stamp

    def post_entry_pose_safe(self, x, y, yaw, observation):
        obstacles, shadows, evidence, _ = observation
        if (not all(math.isfinite(v) for v in (x, y, yaw))
                or not self.is_robot_footprint_safe(x, y, yaw, obstacles, shadows)):
            return False
        points = list(self.sample_robot_footprint(x, y, yaw))
        if not all(self.is_inside_elevator(px, py) for px, py in points):
            return False
        # The body already occupies its current footprint; beams there may be
        # self-occluded. Newly occupied space needs explicit current ray evidence.
        new = [(px, py) for px, py in points if
               self.distance_from_obstacle_to_footprint(
                   self.robot_x, self.robot_y, self.robot_yaw, px, py) > .01]
        return not new or all(evidence.coverage(new, margin=.05) == 1)

    def post_entry_score(self, x, y, obstacles):
        local_x, local_y = self.world_to_elevator_local(x, y)
        return min(self.distance_to_nearest_obstacle(x, y, obstacles), 1.) * 10. - abs(local_x)*3. + local_y*2.

    def post_entry_admission(self, x, y):
        candidate = getattr(self, 'post_entry_candidate', None)
        now, _ = self.lift_times()
        return (self.post_entry_update_pending() and candidate is not None
                and (x, y) == candidate[:2] and self.post_entry_ready()
                and self.post_entry_update_min_distance_m <= math.hypot(
                    x-self.robot_x, y-self.robot_y) <= self.post_entry_update_max_distance_m
                and now - self.post_entry_arrival_at <= self.post_entry_update_window_sec)

    def select_post_entry_goal(self, observation):
        best = self.find_best_goal(*observation[:2])
        if best is None:
            return None
        yaw = self.goal_footprint_yaw()
        old_x, old_y = self.post_entry_previous_goal
        # Compare against the previous GOAL using the new observation,
        # rather than trying to correct Nav2's normal arrival tolerance.
        baseline = (self.post_entry_score(old_x, old_y, observation[0])
                    if self.post_entry_pose_safe(old_x, old_y, yaw, observation) else None)
        choices = [c for c in self.candidate_diagnostics['cells']
                   if c['type'] == 'free' and c['score'] is not None
                   and self.post_entry_update_min_distance_m <= math.hypot(
                       c['x']-self.robot_x, c['y']-self.robot_y) <= self.post_entry_update_max_distance_m
                   and math.hypot(c['x']-old_x, c['y']-old_y) >= self.post_entry_update_min_distance_m
                   and (baseline is None or c['score'] >= baseline + self.post_entry_update_min_score_gain)]
        goal = next(((c['x'], c['y']) for c in sorted(choices, key=lambda c: c['score'], reverse=True)
                     if self.post_entry_pose_safe(c['x'], c['y'], yaw, observation)), None)
        return goal

    @motion_locked
    def post_entry_update_tick(self):
        if not self.post_entry_update_pending():
            return False
        now, _ = self.lift_times()
        if self.stop_active or self.shutdown_requested:
            self.finish_post_entry_update('OWNER_STOPPED')
            return True
        if now - self.post_entry_arrival_at > self.post_entry_update_window_sec:
            self.finish_post_entry_update('NO_UPDATE_WITHIN_OBSERVATION_WINDOW')
            return True
        if not self.post_entry_ready():
            return True
        if self.path_checking:
            return True
        try:
            observation = self.post_entry_observation()
            goal = self.select_post_entry_goal(observation)
            if goal is None:
                self.finish_post_entry_update('CURRENT_POSITION_RETAINED')
                return True
        except ValueError:
            self.post_entry_candidate = None
            return True
        previous = self.post_entry_candidate
        self.post_entry_candidate = (*goal, observation[3], now)
        # Confirm the same region in two distinct scans separated by >= .5 s.
        if (previous is None or math.hypot(goal[0]-previous[0], goal[1]-previous[1]) > .1):
            return True
        self.post_entry_candidate = (*goal, observation[3], previous[3])
        if observation[3] <= previous[2] or now-previous[3] < .5:
            return True
        if not self.path_client.server_is_ready():
            self.finish_post_entry_update('PLANNER_UNAVAILABLE')
            return True
        self.path_checking = True
        generation, epoch = self.post_entry_generation, self.motion_epoch
        request = ComputePathToPose.Goal()
        request.goal = self.create_goal_pose(*goal)
        request.use_start = False
        try:
            future = self.path_client.send_goal_async(request)
            future.add_done_callback(lambda f: self.post_entry_path_accepted(f, generation, epoch))
        except Exception:
            self.finish_post_entry_update('PLANNER_UNAVAILABLE')
        return True

    def post_entry_callback_current(self, generation, epoch):
        return (generation == self.post_entry_generation and epoch == self.motion_epoch
                and self.post_entry_candidate is not None
                and self.post_entry_admission(*self.post_entry_candidate[:2]))

    @motion_locked
    def post_entry_path_accepted(self, future, generation, epoch):
        try:
            handle = future.result()
            if not handle.accepted:
                if generation == self.post_entry_generation:
                    self.finish_post_entry_update('PATH_REJECTED')
                return
            if not self.post_entry_callback_current(generation, epoch):
                handle.cancel_goal_async()
                if generation == self.post_entry_generation:
                    self.finish_post_entry_update('PATH_ADMISSION_CHANGED')
                return
            handle.get_result_async().add_done_callback(
                lambda f: self.post_entry_path_result(f, generation, epoch))
        except Exception:
            if generation == self.post_entry_generation:
                self.finish_post_entry_update('PATH_EXCEPTION')

    @motion_locked
    def post_entry_path_result(self, future, generation, epoch):
        if generation != self.post_entry_generation:
            return
        if not self.post_entry_callback_current(generation, epoch):
            self.finish_post_entry_update('PATH_ADMISSION_CHANGED')
            return
        try:
            result = future.result()
            path = result.result.path
            if result.status != GoalStatus.STATUS_SUCCEEDED or not path.poses:
                raise ValueError('PATH_UNAVAILABLE')
            x, y = self.post_entry_candidate[:2]
            self.validate_post_entry_path(path, x, y, self.post_entry_observation())
            # submit_navigation rechecks the fresh IMU/body/door/owner gates.
            if not self.send_nav_goal(x, y, 'entry_adjust'):
                raise ValueError('ADMISSION_CHANGED')
        except Exception:
            self.finish_post_entry_update('PATH_OR_ADMISSION_UNAVAILABLE')
            return
        self.post_entry_pending = False
        self.post_entry_driving = True
        self.path_checking = False
        self.current_goal_x, self.current_goal_y = x, y
        self.post_entry_reason = 'UPDATING'
        self.safety_event('post_entry_update_requested', x=x, y=y)
        self.publish_status('入室後に確認した空き場所へ位置を調整します')

    def validate_post_entry_path(self, path, x, y, observation):
        if path.header.frame_id != 'map':
            raise ValueError('PATH_FRAME')
        last = (self.robot_x, self.robot_y, self.robot_yaw)
        length = 0.
        for pose in path.poses:
            p, q = pose.pose.position, pose.pose.orientation
            if not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)) or abs(
                    q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) > 1e-3:
                raise ValueError('PATH_POSE')
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            distance = math.hypot(p.x-last[0], p.y-last[1])
            turn = math.atan2(math.sin(yaw-last[2]), math.cos(yaw-last[2]))
            length += distance
            if length > self.post_entry_update_max_distance_m * 1.5:
                raise ValueError('PATH_TOO_LONG')
            steps = max(1, math.ceil(distance/.05), math.ceil(abs(turn)/.1))
            for i in range(steps+1):
                t = i/steps
                if not self.post_entry_pose_safe(last[0]+(p.x-last[0])*t,
                        last[1]+(p.y-last[1])*t, last[2]+turn*t, observation):
                    raise ValueError('PATH_NOT_OBSERVED_FREE_INSIDE')
            last = p.x,p.y,yaw
        if math.hypot(last[0]-x,last[1]-y) > .05:
            raise ValueError('PATH_ENDPOINT')
