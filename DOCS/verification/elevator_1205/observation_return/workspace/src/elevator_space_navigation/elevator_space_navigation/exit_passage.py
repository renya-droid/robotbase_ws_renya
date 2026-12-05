"""Inspect the boarding cabin, doorway and landing before starting an exit."""
import math

from .observation import ScanEvidence


EXIT_PROMPT = '先に降ります。道を開けてください。'
SIDE_LABELS = {'inside': 'かご内', 'outside': '廊下側', 'doorway': '敷居付近'}


def exit_blockers(points, *, start, goal, door_width, half_width, end_margin, inner_plane):
    """Count returns along the approach to the aperture and onward to the landing."""
    start_x, start_y = start
    goal_x, goal_y = goal
    blockers = dict.fromkeys(SIDE_LABELS, 0)
    for x, y in points:
        if not goal_y-end_margin <= y <= start_y:
            continue
        if y >= inner_plane:
            span = start_y-inner_plane
            center = start_x*(y-inner_plane)/span if span > 0 else 0.
        elif y <= 0:
            center = goal_x*min(1., y/goal_y)
        else:
            center = 0.
        width = min(half_width, door_width*.5-.04) if -.15 <= y <= inner_plane+.15 else half_width
        if abs(x-center) > width:
            continue
        side = 'inside' if y > inner_plane+.15 else 'outside' if y < -.15 else 'doorway'
        blockers[side] += 1
    return blockers


class ExitPassage:
    def setup_exit_passage(self):
        self.declare_parameter('exit_passage_enabled', False)
        self.declare_parameter('exit_passage_inner_planes_m', [0.])
        self.exit_passage_enabled = self.get_parameter('exit_passage_enabled').value
        self.exit_passage_inner_planes_m = self.get_parameter('exit_passage_inner_planes_m').value
        if type(self.exit_passage_enabled) is not bool or not all(
                type(x) in (int, float) and math.isfinite(x) and 0 <= x <= .5
                for x in self.exit_passage_inner_planes_m):
            raise ValueError('Invalid exit passage settings')
        if self.exit_passage_enabled and (not self.lift_cycle_enabled or not self.use_door_based_elevator):
            raise ValueError('Exit passage monitoring requires lift/IMU and door geometry')
        self.reset_exit_passage()

    def reset_exit_passage(self):
        self.exit_passage_state = 'IDLE'
        self.exit_passage_counts = dict.fromkeys(SIDE_LABELS, 0)
        self.exit_passage_clear_since = None
        self.exit_passage_clear_first_scan = None
        self.exit_passage_prompt = False

    def exit_passage_observation(self):
        if not self.inputs_valid() or not self.elevator_geometry_valid or self.latest_scan is None:
            raise ValueError('EXIT_PASSAGE_INPUTS_UNAVAILABLE')
        if self.observation_guard_enabled:
            observation = self.get_observation()
            evidence = observation.get('evidence')
        else:
            evidence = ScanEvidence(self.latest_scan, (self.robot_x, self.robot_y, self.robot_yaw),
                                    min_valid=30, min_fraction=0.)
        if evidence is None or evidence.reason != 'OK':
            raise ValueError('EXIT_PASSAGE_SCAN_UNAVAILABLE')
        scan_stamp = evidence.scan.header.stamp
        samples = list(evidence.points()) + self.get_hokuyo_obstacles(cabin_only=False)
        origin = self.world_to_elevator_local(self.robot_x, self.robot_y)
        cabin = getattr(self, 'bank_selected', None)
        planes = self.exit_passage_inner_planes_m
        index = cabin if isinstance(cabin, int) and 0 <= cabin < len(planes) else 0
        inner_plane = planes[index] if planes else 0.
        # The bank offsets describe the departure geometry. After a before-exit
        # map handoff, the active arrival geometry defines the aperture.
        if getattr(self, 'arrival_map_ready', False):
            inner_plane = 0.
        if getattr(self, 'arrival_map_ready', False) and getattr(self, 'arrival_exit_local_pose', []):
            goal = tuple(self.arrival_exit_local_pose[:2])
        else:
            goal = (self.manual_exit_local_x, self.manual_exit_local_y)
        if origin[1] <= inner_plane or goal[1] >= 0. or self.door_width <= .08:
            raise ValueError('EXIT_PASSAGE_GEOMETRY_UNAVAILABLE')
        points = (self.world_to_elevator_local(float(x), float(y)) for x, y in samples
                  if self.distance_from_obstacle_to_footprint(
                      self.robot_x,self.robot_y,self.robot_yaw,x,y) > .01)
        # Preserve the aisle between the base and its goal, including the
        # parking footprint beyond the goal. Outside returns are kept.
        result = exit_blockers(points, start=origin, goal=goal, door_width=self.door_width,
                               half_width=max(self.robot_left_width,self.robot_right_width)+.06,
                               end_margin=max(self.robot_front_length,self.robot_rear_length),
                               inner_plane=inner_plane)
        return result, scan_stamp.sec+scan_stamp.nanosec/1e9

    def exit_passage_ready(self, *, only_blocked_status=False):
        if not getattr(self, 'exit_passage_enabled', False):
            return True
        now, ros = self.lift_times()
        raw, confirmed_open, _, door_counts = self.get_door_state()
        was_prompting = self.exit_passage_prompt
        self.exit_passage_prompt = False
        reasons = ()
        state = 'OBSERVATION_PENDING'
        try:
            if (self.stop_active or self.shutdown_requested or self.operation_finished
                    or self.doorway_region() != 'INSIDE'
                    or not self.lift_body_stopped(now, ros)
                    or self.lift_cycle.phase not in ('WAIT_DESTINATION', 'READY_EXIT')
                    or self.lift_cycle.packet_state != 'STOPPED_ESTIMATED'
                    or not self.lift_cycle.fresh(now,ros)):
                raise ValueError('EXIT_PASSAGE_NOT_STATIONARY_AT_ARRIVAL')
            self.exit_passage_counts, stamp = self.exit_passage_observation()
            # Require a fresh observation after lift stop. An earlier cabin
            # obstruction or old corridor observation does not carry over.
            if stamp <= self.lift_cycle.stop_confirmed_ros:
                raise ValueError('EXIT_PASSAGE_SCAN_BEFORE_LIFT_STOP')
            reasons = tuple(side for side, count in self.exit_passage_counts.items() if count)
            state = 'BLOCKED' if reasons else 'CLEAR' if confirmed_open else 'DOOR_WAIT'
        except ValueError:
            self.exit_passage_counts = dict.fromkeys(SIDE_LABELS, 0)
            stamp = 0.

        if state == 'CLEAR':
            if self.exit_passage_clear_since is None:
                self.exit_passage_clear_since = now
                self.exit_passage_clear_first_scan = stamp
            ready = (now-self.exit_passage_clear_since >= .5
                     and stamp > self.exit_passage_clear_first_scan)
            state = 'CLEAR' if ready else 'CLEAR_CONFIRMING'
        else:
            self.exit_passage_clear_since = None
            self.exit_passage_clear_first_scan = None
            ready = False

        # Door-face returns alone may be the moving panel. Prompt for a
        # separate obstruction only when current evidence shows an opening.
        if state == 'BLOCKED' and (confirmed_open or
                (raw in ('OPEN','BLOCKED') and door_counts.get('open',0) >= 5)):
            self.exit_passage_prompt = 'inside' in reasons or 'outside' in reasons
        previous = self.exit_passage_state
        self.exit_passage_state = state
        voice = getattr(self, 'voice', None)
        if voice is not None:
            if self.exit_passage_prompt:
                voice.repeat('exit_clear_way', interval=12.)
            elif was_prompting:
                voice.stop_repeat()
        if state != previous:
            self.safety_event('exit_passage_state', passage_state=state,
                              obstacle_counts=self.exit_passage_counts)
        if state == 'BLOCKED':
            location = '・'.join(SIDE_LABELS[side] for side in reasons)
            prompt = '。'+EXIT_PROMPT if self.exit_passage_prompt else ''
            self.publish_status(f'降車待ち：{location}の通路に反射を検出{prompt}')
        elif not only_blocked_status and state == 'OBSERVATION_PENDING':
            self.publish_status('降車待ち：新しいLiDAR・車体停止を確認しています')
        elif not only_blocked_status and state == 'CLEAR_CONFIRMING':
            self.publish_status('降車待ち：通路が空いたことを確認しています')
        return ready
