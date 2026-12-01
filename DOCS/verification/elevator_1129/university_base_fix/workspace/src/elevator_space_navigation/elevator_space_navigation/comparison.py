"""Candidate ablation using the live node's geometry; no ROS dependency."""
import math
from collections import Counter
from .terminal_sweep import terminal_turn_blocked, terminal_turn_radius
from .boarding_admission import AREA_DEFAULTS


def evaluate_cell(node, x, y, obstacles, shadows):
    """All applicable predicates, independently evaluated on the same input.

    Exit evidence deliberately retains the legacy sampled CENTER LINE definition.
    Unknown means the legacy finite-return shadow, not all unobserved space.
    """
    yaw = node.goal_footprint_yaw()
    samples = list(node.sample_robot_footprint(x, y, yaw))
    base, unknown, exit_reasons = [], [], []
    if node.is_too_close_to_static_wall(x, y):
        base.append('center_static_wall_clearance')
    if node.is_in_door_front_area(x, y):
        base.append('door_front_stop_prohibited')
    if node.distance_to_nearest_obstacle(x, y, obstacles) < node.safe_distance:
        base.append('center_obstacle_clearance')
    if node.use_elevator_polygon and any(not node.is_inside_elevator(*p) for p in samples):
        base.append('footprint_outside_cabin')
    if any(node.is_wall_on_static_map(*p) for p in samples):
        base.append('footprint_static_wall_margin')
    gap = min((node.distance_from_obstacle_to_footprint(x, y, yaw, *p)
               for p in obstacles), default=None)
    if gap is not None and gap < node.safe_distance:
        base.append('footprint_obstacle_clearance')
    if node.is_narrow_between_obstacles(x, y, obstacles):
        base.append('narrow_between_obstacles')
    if node.is_in_unknown_shadow(x, y, shadows):
        unknown.append('center_unknown_shadow')
    if any(node.is_in_unknown_shadow(*p, shadows) for p in samples):
        unknown.append('footprint_unknown_shadow')
    if not node.is_exit_path_clear(x, y, obstacles, shadows):
        exit_reasons.append(node.last_exit_rejection['reason'])
    turn = ['terminal_turn_static_wall'] if terminal_turn_blocked(node,x,y) else []
    mode = node.comparison_method
    reasons = base + turn + (unknown if mode in ('B', 'C') else []) + (exit_reasons if mode == 'C' else [])
    primary = reasons[0] if reasons else 'candidate'
    kind = ('free' if not reasons else 'wall' if primary == 'center_static_wall_clearance'
            else 'door_front' if primary == 'door_front_stop_prohibited'
            else 'unknown' if primary in unknown else 'exit_blocked' if primary in exit_reasons
            else 'danger')
    return dict(x=x, y=y, yaw=yaw, type=kind, reason=primary, reasons=reasons,
                base_reasons=base, terminal_turn_reasons=turn, terminal_turn_radius_m=terminal_turn_radius(node), unknown_reasons=unknown, exit_reasons=exit_reasons,
                lidar_body_gap_m=gap, score=None)


def comparison_summary(cells, method, limits=None):
    limits = limits or AREA_DEFAULTS
    n = len(cells)
    base = sum(bool(c['base_reasons']) for c in cells)
    danger = sum(bool(c['base_reasons']) and c['base_reasons'][0] not in (
        'center_static_wall_clearance', 'door_front_stop_prohibited') for c in cells)
    unknown = sum(bool(c['unknown_reasons']) for c in cells)
    union = sum(bool((c['base_reasons'] and c['base_reasons'][0] not in (
        'center_static_wall_clearance', 'door_front_stop_prohibited'))
        or (method != 'A' and c['unknown_reasons'])) for c in cells)
    reasons = []
    # Common base protection; exit rejections do not change this denominator/gate.
    if n and 100 * danger / n >= limits['entry_max_danger_rate_pct']:
        reasons.append('BASE_AREA_LIMIT')
    if method != 'A' and n and 100 * unknown / n >= limits['entry_max_unknown_rate_pct']:
        reasons.append('UNKNOWN_AREA_LIMIT')
    if method != 'A' and n and 100 * union / n >= limits['entry_max_danger_unknown_rate_pct']:
        reasons.append('BASE_UNKNOWN_UNION_LIMIT')
    if not n:
        reasons.append('NO_SURVEY_CELLS')
    if not any(c['type'] == 'free' for c in cells):
        reasons.append('NO_VALID_CANDIDATE')
    if any(c['exit_reasons'] for c in cells) and method == 'C' and reasons:
        reasons.append('EXIT_CONDITION_FAILED')
    shadow_excluded = sum(not c['base_reasons'] and not c.get('terminal_turn_reasons') and bool(c['unknown_reasons']) for c in cells)
    return dict(method=method, total_count=n,
                shadow_candidate_exclusions=shadow_excluded if method != 'A' else 0,
                shadow_gate_reasons=[r for r in reasons if r in ('UNKNOWN_AREA_LIMIT', 'BASE_UNKNOWN_UNION_LIMIT')],
                valid_count=sum(c['type'] == 'free' for c in cells),
                terminal_turn_rejected_count=sum(bool(c.get('terminal_turn_reasons')) for c in cells),
                base_rejected_count=base, base_danger_count=danger, shadow_overlap_count=unknown,
                exit_rejected_count=sum(bool(c['exit_reasons']) for c in cells),
                base_rate_pct=100 * base / n if n else None,
                base_danger_rate_pct=100 * danger / n if n else None,
                shadow_rate_pct=100 * unknown / n if n else None,
                reason_counts=dict(Counter(r for c in cells for r in c['reasons'])),
                gate_reasons=reasons)


class StableSelection:
    """Confirm a goal on distinct scan stamps; hazards reset immediately."""
    def __init__(self, count=1, hold_sec=0., tolerance_m=.10):
        if type(count) is not int or count < 1:
            raise ValueError('confirmation count must be a positive integer')
        if any(not math.isfinite(v) or v < 0 for v in (hold_sec, tolerance_m)):
            raise ValueError('stability settings must be finite and nonnegative')
        self.required, self.hold, self.tolerance = count, hold_sec, tolerance_m
        self.reset()

    def reset(self):
        self.anchor = self.since = self.stamp = None
        self.count = 0

    def update(self, goal, stamp, now):
        if goal is None:
            self.reset()
            return False
        if self.anchor is None or math.dist(goal[:2], self.anchor[:2]) > self.tolerance:
            self.anchor, self.since, self.count, self.stamp = goal, now, 0, None
        if stamp != self.stamp:
            self.count += 1
            self.stamp = stamp
        return self.count >= self.required and now - self.since >= self.hold
