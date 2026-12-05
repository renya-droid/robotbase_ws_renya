"""Production predicate replay and trial lifecycle, without a ROS context or driving."""
import csv
from concurrent.futures import Future
import importlib.util
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS

import pytest
from action_msgs.msg import GoalStatus
from std_msgs.msg import String

from elevator_space_navigation.comparison import StableSelection, comparison_summary, evaluate_cell
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.research_ros import ResearchLink
from elevator_space_navigation.trial_record import TrialRecord, outcome
from test_motion_watchdog import Harness, Publisher

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT/'analysis/thesis_comparison/replay.py').is_file():
    pytest.skip('実機用配布には卒論リプレイ用analysis/thesis_comparisonを含めていません',allow_module_level=True)
spec = importlib.util.spec_from_file_location('thesis_replay', ROOT/'analysis/thesis_comparison/replay.py')
replay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(replay)


@pytest.fixture
def selector(tmp_path):
    m = replay.model(tmp_path/'map')
    m.robot_x, m.robot_y = m.elevator_local_to_world(0., -.8)
    m.robot_yaw = m.goal_footprint_yaw()
    m.latest_scan = NS()
    return m


def test_identical_input_generation_scoring_and_nested_candidate_sets(selector):
    m = selector
    observations = [(m.elevator_local_to_world(.65, 1.))]
    # One actual finite-return shadow with the same sensor origin in all modes.
    ox, oy = observations[0]
    import math
    shadows = [dict(hit_range=math.hypot(ox-m.robot_x, oy-m.robot_y),
                    scan_angle=m.normalize_angle(math.atan2(oy-m.robot_y, ox-m.robot_x)-m.robot_yaw))]
    sets, cells = {}, {}
    for mode in ('A', 'B', 'C'):
        m.comparison_method = mode
        m.find_best_goal(observations, shadows)
        cells[mode] = {(c['x'], c['y']): c for c in m.cells}
        sets[mode] = {p for p, c in cells[mode].items() if c['type'] == 'free'}
    assert cells['A'].keys() == cells['B'].keys() == cells['C'].keys()
    assert sets['C'] <= sets['B'] < sets['A']
    for p in sets['C']:
        assert cells['A'][p]['score'] == cells['B'][p]['score'] == cells['C'][p]['score']
    for mode in cells:
        for c in cells[mode].values():
            assert c['base_reasons'] == cells['A'][(c['x'], c['y'])]['base_reasons']


def test_exit_definition_independent_of_entry_detour(selector):
    m = selector
    obstacle = [m.elevator_local_to_world(0., .12)]
    x, y = m.elevator_local_to_world(.5, 1.5)
    m.comparison_method = 'B'
    b = evaluate_cell(m, x, y, obstacle, [])
    m.comparison_method = 'C'
    c = evaluate_cell(m, x, y, obstacle, [])
    assert not b['base_reasons'] and b['type'] == 'free'
    assert c['type'] == 'exit_blocked'
    assert c['exit_reasons'] == ['exit_center_obstacle_clearance']
    # This does not imply Nav2 cannot find a curved entry/exit path.


def test_all_reasons_and_missing_gap(selector):
    m = selector
    p = m.elevator_local_to_world(0., .3)
    c = evaluate_cell(m, *p, [p], [])
    assert 'door_front_stop_prohibited' in c['reasons']
    assert 'center_obstacle_clearance' in c['reasons']
    assert 'footprint_obstacle_clearance' in c['reasons']
    assert c['reason'] == c['reasons'][0] and c['lidar_body_gap_m'] == 0.
    assert evaluate_cell(m, *p, [], [])['lidar_body_gap_m'] is None


def test_zero_denominator():
    s = comparison_summary([], 'C')
    assert s['shadow_rate_pct'] is None and s['base_rate_pct'] is None
    assert 'NO_SURVEY_CELLS' in s['gate_reasons']
    assert 'NO_VALID_CANDIDATE' in s['gate_reasons']


def test_stability_distinct_scans_anchor_and_immediate_reset():
    s = StableSelection(2, 1., .1)
    assert not s.update((0., 0., 1.), 1, 0.)
    assert not s.update((0., 0., 1.), 1, 2.)  # repeated scan is not new evidence
    assert s.update((.05, 0., 1.), 2, 2.)
    assert not s.update((.2, 0., 1.), 3, 3.)  # drift measured from the anchor
    assert not s.update(None, 4, 4.)
    assert s.count == 0 and s.anchor is None


@pytest.mark.parametrize('code,reason,expected', [
    ('GOAL_REACHED', '', 'SUCCESS'), ('NG_MANUAL_STOP', '', 'INTERRUPTED'),
    ('NG_SAFETY_STOP', 'INPUT_INVALID scan:STALE_STAMP', 'INPUT_FAULT'),
    ('NG_SAFETY_STOP', 'EXPERIMENT_TIMEOUT', 'TIMEOUT'),
    ('NG_NO_PATH', '', 'DECLINED'), ('NG_NAV_FAILED', '', 'NAV2_FAILURE'),
    ('NG_MAP_SWITCH', '', 'MAP_SWITCH_FAILURE')])
def test_outcome_categories(code, reason, expected):
    assert outcome(code, reason) == expected


def test_record_once_threads_restart_and_disk(tmp_path):
    t = [10.]
    r = TrialRecord(str(tmp_path), clock=lambda: t[0])
    first = r.begin('empty', 'C', {'k': 1}, 100.)
    r.decision('ENTRY_ALLOWED', ['OK'], 101., selected={'x': 1}, metrics={'n': 3})
    r.phase('entry', True); t[0] += 2.; r.phase('entry', False)
    r.result('GOAL_REACHED')
    # A late stop before normal-profile confirmation overrides provisional success.
    r.result('NG_MANUAL_STOP')
    threads = [threading.Thread(target=r.finish, args=(103.,)) for _ in range(6)]
    for worker in threads: worker.start()
    for worker in threads: worker.join()
    assert len(r.rows) == 1 and r.rows[0]['outcome'] == 'INTERRUPTED'
    assert r.rows[0]['entry_duration_sec'] == 2.
    second = r.begin('empty', 'A', {'k': 2}, 104.)
    assert second != first and r.latest is None and r.current['selected'] is None
    r.result('NG_NO_PATH'); r.finish(105.)
    r.close()
    assert not r.error
    rows = list(csv.DictReader((r.directory/'trials.csv').open()))
    history = [json.loads(line) for line in (r.directory/'decisions.jsonl').read_text().splitlines()]
    assert len(rows) == 2 and rows[1]['boarding_denominator'] == '0'
    assert history[0]['trial_id'] == first and rows[1]['selected_json'] == 'null'


class ResearchHarness(ResearchLink, Harness):
    def __init__(self, monkeypatch):
        Harness.__init__(self, monkeypatch)
        self.research_record = TrialRecord(clock=lambda: self.now)
        self.comparison_method = 'C'
        self.experiment_condition = 'test'
        self.experiment_timeout_sec = 30.
        self.selection_stability = StableSelection(2, 1., .1)
        self.decision_pub = Publisher()
        self.research_wait_signature = None
        self.dynamic_costmap_profile = True
        self.costmap_profile_state = 'entry'
        self.costmap_profile_success = True
        self.costmap_profile_request = None
        self.map_yaml_path = '/nonexistent-test-map'
        self.entry_enabled = False
        self.entry_start_topic = '/elevator_entry_start'
        self.use_odom_pose = True
        self.get_parameters_by_prefix = lambda _: {}

    def publish_experiment_result(self, text):
        self.results.append(text)
        self.research_result(text)


def test_success_waits_for_nav_terminal_and_normal_profile(monkeypatch):
    h = ResearchHarness(monkeypatch)
    h.entry_start_callback(NS(data=True))
    r = h.research_record
    assert r.current
    h.publish_experiment_result('GOAL_REACHED,0,0,0')
    h.operation_finished = True
    h._research_tick_locked()
    assert not r.rows
    h.costmap_profile_state = 'normal'
    h._research_tick_locked(); h._research_tick_locked()
    assert len(r.rows) == 1 and r.rows[0]['outcome'] == 'SUCCESS'


@pytest.mark.parametrize('fault', ['old_stamp', 'outage', 'manual', 'timeout'])
def test_stop_cancel_and_no_cross_trial_leakage(monkeypatch, fault):
    h = ResearchHarness(monkeypatch)
    h.entry_start_callback(NS(data=True))
    r = h.research_record
    old = r.current['trial_id']
    h.stop_latching_enabled = False
    h.fresh()  # reset clears old door evidence; require a fresh open observation.
    goal = h.accepted_goal()
    if fault in ('old_stamp', 'outage'):
        h.now += 2.
        if fault == 'old_stamp':
            from test_motion_watchdog import message
            for tracker in h.input_trackers.values(): tracker.receive(message(100.), h.now)
        h.watchdog_tick()
    elif fault == 'timeout':
        h.now += 31.; h._research_tick_locked()
    else:
        h.request_motion_stop()
    h._research_tick_locked()
    assert not r.rows and goal.cancel_calls == 1
    goal.result.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    h._research_tick_locked(); h._research_tick_locked()
    assert len(r.rows) == 1 and r.rows[0]['trial_id'] == old
    expected = 'INPUT_FAULT' if fault in ('outage', 'old_stamp') else 'TIMEOUT' if fault == 'timeout' else 'INTERRUPTED'
    assert r.rows[0]['outcome'] == expected
    h.fresh(); h.entry_start_callback(NS(data=True))
    assert r.current['trial_id'] != old and r.current['selected'] is None


def test_mode_parameters_read_only(monkeypatch):
    h = ResearchHarness(monkeypatch)
    descriptors = {}
    def declare(name, value, descriptor):
        h.params[name] = value
        descriptors[name] = descriptor
    h.declare_parameter = declare
    h.create_timer = lambda *a, **k: None
    h.setup_research()
    assert descriptors['comparison_method'].read_only
    assert all(d.read_only for d in descriptors.values())
    assert h.comparison_method == 'legacy' and h.research_record is None


def test_optional_nonfinite_config_is_explicit_not_a_missing_measurement():
    r = TrialRecord()
    r.begin('test', 'C', {'optional': float('nan'), 'nested': [float('inf')]}, 1.)
    config = json.loads(r.current['config_json'])
    assert config['optional'] == {'nonfinite_parameter': 'nan'}
    assert config['nested'] == [{'nonfinite_parameter': 'inf'}]



def test_cancellation_timeout_is_saved_once_as_unconfirmed(monkeypatch):
    h = ResearchHarness(monkeypatch)
    h.entry_start_callback(NS(data=True)); h.fresh()
    h.accepted_goal(); h.request_motion_stop()
    h.now += h.cancel_timeout_sec + .1
    h.watchdog_tick()
    assert h.operation_phase == 'CANCEL_TIMEOUT'
    h._research_tick_locked(); h._research_tick_locked()
    assert len(h.research_record.rows) == 1
    assert h.research_record.rows[0]['nav_unresolved'] is True


def test_stale_planner_callback_does_not_write_to_new_trial(monkeypatch):
    h = ResearchHarness(monkeypatch)
    h.entry_start_callback(NS(data=True))
    epoch = h.motion_epoch
    h.request_motion_stop(); h._research_tick_locked()
    h.stop_active = False; h.fresh()
    h.entry_start_callback(NS(data=True))
    sequence = h.research_record.current['sequence']
    ElevatorEntryMapDiff.path_result_callback(h, Future(), 0., 1., epoch=epoch)
    assert h.research_record.current['sequence'] == sequence
    assert h.research_record.current['selected'] is None


def test_summary_keeps_decision_reason_separate_from_terminal_reason():
    r = TrialRecord()
    r.begin('empty', 'C', {'use_full_door_cycle': True}, 1.)
    r.decision('ENTRY_ALLOWED', ['ENTRY_PATH_CONFIRMED'], 2.)
    r.result('GOAL_REACHED', 'GOAL_REACHED')
    row = r.finish(3., False, True)
    assert row['primary_reason'] in json.loads(row['reasons_json'])
    assert row['result_reason'] == 'GOAL_REACHED'


def test_summarizer_denominators_and_duplicate_rejection(tmp_path):
    spec = importlib.util.spec_from_file_location('thesis_summary', ROOT/'analysis/thesis_comparison/summarize.py')
    summary = importlib.util.module_from_spec(spec); spec.loader.exec_module(summary)
    r = TrialRecord(str(tmp_path))
    r.begin('same', 'C', {'use_full_door_cycle': True}, 1.)
    r.phase('entry', True); r.result('GOAL_REACHED'); r.finish(2., False, True)
    r.begin('same', 'C', {'use_full_door_cycle': True}, 3.)
    r.result('DECLINED'); r.finish(4.)
    r.close()
    path = r.directory/'trials.csv'
    result = summary.summarize([path])[0]
    assert result['success_per_accepted_trial'] == .5
    assert result['success_per_boarded_trial'] == 1.
    assert result['outcomes'] == {'SUCCESS': 1, 'DECLINED': 1}
    with pytest.raises(ValueError, match='duplicate'):
        summary.summarize([path, path])
