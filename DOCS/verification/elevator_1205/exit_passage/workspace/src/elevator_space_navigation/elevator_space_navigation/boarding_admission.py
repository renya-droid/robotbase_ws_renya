"""Configurable candidate-area limits and preboarding skip/retry lifecycle."""
import math
import time

AREA_DEFAULTS = dict(entry_max_danger_rate_pct=90., entry_max_unknown_rate_pct=90.,
                     entry_max_danger_unknown_rate_pct=90.)
SKIP_PHASES = ('WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN')
REASON_TEXT = dict(DANGER_AREA_LIMIT='危険領域の割合がしきい値以上',
                   UNKNOWN_AREA_LIMIT='未観測領域の割合がしきい値以上',
                   DANGER_UNKNOWN_AREA_LIMIT='危険・未観測領域の合計がしきい値以上',
                   NO_SURVEY_CELLS='探索できる領域なし', NO_VALID_CANDIDATE='安全な停車場所なし',
                   ENTRY_PATH_REJECTED='経路生成を受付できません',
                   ENTRY_PATH_UNAVAILABLE='進入できる経路なし', ENTRY_PATH_CURVED='経路の曲がりが過大',
                   DOORWAY_OCCUPIED_TIMEOUT='ドア付近の障害物が解消しません')


def validate_boarding_settings(settings):
    for key, default in AREA_DEFAULTS.items():
        value = settings.get(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 100:
            raise ValueError(key + ' must be in (0, 100]')
    if type(settings.get('boarding_skip_enabled', True)) is not bool:
        raise ValueError('boarding_skip_enabled must be boolean')
    timeout = settings.get('boarding_skip_timeout_sec', 180.)
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout < 0:
        raise ValueError('boarding_skip_timeout_sec must be nonnegative (0 disables the wait timeout)')
    if settings.get('boarding_skip_enabled', True) and not settings.get('use_door_open_check', True):
        raise ValueError('boarding skip requires use_door_open_check')


def area_gate_reasons(stats, limits=None):
    """Percentages describe excluded candidate cells, not people or occupancy."""
    limits = limits or AREA_DEFAULTS
    if not stats or not stats['total_count']:
        return ['NO_SURVEY_CELLS']
    danger, unknown = stats['danger_rate'], stats['unknown_rate']
    return [reason for value, key, reason in (
        (danger, 'entry_max_danger_rate_pct', 'DANGER_AREA_LIMIT'),
        (unknown, 'entry_max_unknown_rate_pct', 'UNKNOWN_AREA_LIMIT'),
        (danger + unknown, 'entry_max_danger_unknown_rate_pct', 'DANGER_UNKNOWN_AREA_LIMIT'),
    ) if value >= limits[key]]


class BoardingAdmission:
    def setup_boarding_admission(self):
        from rcl_interfaces.msg import ParameterDescriptor

        defaults = dict(AREA_DEFAULTS, boarding_skip_enabled=True, boarding_skip_timeout_sec=180.)
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
            setattr(self, key, self.get_parameter(key).value)
        settings = {k: getattr(self, k) for k in defaults}
        settings['use_door_open_check'] = self.use_door_open_check
        validate_boarding_settings(settings)
        self.reset_boarding_admission()

    def reset_boarding_admission(self):
        self.boarding_skip_count = 0
        self.boarding_skip_reason = None
        self.boarding_skip_started = None
        self.boarding_skip_barrier_ros = None
        self.boarding_skip_closed_ros = None
        self.entry_area_rejection = []

    def boarding_snapshot(self):
        return dict(enabled=getattr(self, 'boarding_skip_enabled', False),
                    count=getattr(self, 'boarding_skip_count', 0),
                    reason=getattr(self, 'boarding_skip_reason', None),
                    waiting=self.operation_phase in SKIP_PHASES,
                    timeout_sec=getattr(self, 'boarding_skip_timeout_sec', 180.),
                    area_gate_reasons=getattr(self, 'entry_area_rejection', []),
                    limits={k: getattr(self, k, v) for k, v in AREA_DEFAULTS.items()},
                    metric='excluded_candidate_cells_pct')

    def skip_boarding(self, reason):
        if not getattr(self, 'boarding_skip_enabled', False):
            return False
        if (self.stop_active or self.shutdown_requested or not self.entry_enabled
                or self.operation_finished):
            return False
        if (self.navigation_unresolved() or self.path_checking
                or self.operation_phase != 'WAIT_INITIAL_OPEN'
                or self.doorway_region() != 'OUTSIDE'):
            self.request_motion_stop('BOARDING_SKIP_NOT_IDLE_OUTSIDE')
            return True
        self.motion_epoch += 1  # Reject callbacks from the abandoned plan.
        self.lift_pending_entry = None
        self.current_goal_x = self.current_goal_y = self.manual_goal_yaw = None
        self.goal_sent = False
        self.entry_path_retry_due = None
        self.entry_path_retry_count = 0
        if getattr(self, 'selection_stability', None):
            self.selection_stability.reset()
        self.boarding_skip_count = getattr(self, 'boarding_skip_count', 0) + 1
        self.boarding_skip_reason = reason
        self.boarding_skip_started = time.monotonic()
        self.boarding_skip_barrier_ros = self.get_clock().now().nanoseconds / 1e9
        self.boarding_skip_closed_ros = None
        self.operation_phase = 'WAIT_SKIP_CLOSE'
        self.safety_event('boarding_skipped', reason=reason, area_stats=self.area_stats,
                          boarding=self.boarding_snapshot())
        self.research_decision('BOARDING_SKIPPED', [reason], metrics=self.area_stats)
        self.announce('no_entry')
        stats = self.area_stats or {}
        text = ' / '.join(REASON_TEXT.get(code, code) for code in reason.split(' / '))
        self.publish_status(
            f'今回の乗車を見送り：{text} '
            f'（危険 {stats.get("danger_rate", 0.):.1f}% / 未観測 {stats.get("unknown_rate", 0.):.1f}%）。'
            'ドア外で次の閉扉・開扉を待ちます')
        return True

    def boarding_door_evidence_after(self, barrier):
        if barrier is None:
            return False
        now = self.get_clock().now().nanoseconds / 1e9
        for key in ('scan', 'pose'):
            stamp = getattr(self, 'last_door_' + key + '_stamp', None)
            tracker = self.input_trackers[key]
            if (stamp is None or not math.isfinite(stamp) or stamp <= barrier
                    or not -tracker.future_tolerance <= now - stamp <= tracker.stamp_timeout):
                return False
        return True

    def observe_boarding_skip_door(self):
        # Called on each door observation so a short CLOSED is not lost between
        # expensive candidate evaluations or costmap-profile callbacks.
        if (self.operation_phase != 'WAIT_SKIP_CLOSE' or self.stop_active
                or self.shutdown_requested or not self.entry_enabled):
            return
        if (self.get_door_state()[2]
                and self.boarding_door_evidence_after(self.boarding_skip_barrier_ros)):
            self.boarding_skip_closed_ros = max(self.last_door_scan_stamp, self.last_door_pose_stamp)
            self.operation_phase = 'WAIT_SKIP_OPEN'
            self.safety_event('boarding_skip_closed_confirmed')
            self.publish_status('見送り後の閉扉を確認：次の開扉を待っています')

    def boarding_wait_tick(self):
        if self.operation_phase not in SKIP_PHASES:
            return False
        if self.stop_active or self.shutdown_requested or not self.entry_enabled:
            return True
        if (self.boarding_skip_timeout_sec > 0
                and time.monotonic() - self.boarding_skip_started >= self.boarding_skip_timeout_sec):
            self.request_motion_stop('BOARDING_SKIP_TIMEOUT')
            return True
        self.stop_route.poll()
        if (not self.stop_route.verified or not self.inputs_valid()
                or self.doorway_region() != 'OUTSIDE' or self.navigation_unresolved()):
            self.request_motion_stop('BOARDING_SKIP_INPUT_OR_OUTSIDE_LOST')
            return True
        self.observe_boarding_skip_door()
        if (self.operation_phase != 'WAIT_SKIP_OPEN' or not self.get_door_state()[1]
                or not self.boarding_door_evidence_after(self.boarding_skip_closed_ros)):
            return True
        # Existing admission checks still own IMU, vehicle-stop and foreign-goal
        # evidence. Never release a safety stop or reuse an old target here.
        if getattr(self, 'lift_cycle_enabled', False) and not self.lift_start_ready():
            self.publish_status('次の開扉を確認：IMU・車体停止などの入室条件を再確認中')
            return True
        self.operation_phase = 'WAIT_INITIAL_OPEN'
        self.door_initial_open_confirmed_at = None
        self.door_wait_start_time = None
        self.exiting_person_wait_start_time = self.exiting_person_clear_start_time = None
        self.exiting_person_stationary_start_time = self.last_exiting_person_center = None
        self.entry_area_rejection = []
        self.clear_candidate_evaluation('BOARDING_RETRY')
        self.safety_event('boarding_skip_retry', boarding=self.boarding_snapshot())
        self.publish_status('次の開扉を確認：空き場所と経路を新しく調べます')
        return True
