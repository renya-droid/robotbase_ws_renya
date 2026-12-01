"""Telemetry presentation and freshness checks; no ROS context or robot I/O."""
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from elevator_progress import ProgressMonitor, format_state
from watch_elevator_status import state_packet


def packet(phase, sequence=1, session='run-a', **changes):
    return dict(phase=phase, state_sequence=sequence, session_id=session, **changes)


def test_closed_wait_explains_the_stall_in_japanese():
    m=ProgressMonitor()
    assert m.observe_state(packet('WAIT_CLOSE', door='BLOCKED',
                                 lift_cycle=dict(phase='WAIT_CLOSE', reason='WAIT_CLOSED_DOOR')), now=10)
    view=m.view(now=11)
    assert view['title']=='乗車後の閉扉確認待ち'
    assert '連続した閉扉確認' in view['reason']
    assert '遮蔽・判定面の手前に反射' in view['details']
    assert view['step']==3 and view['fresh']


def test_destination_wait_distinguishes_automatic_and_manual():
    auto=format_state(packet('WAIT_DESTINATION', lift_cycle=dict(auto_exit_after_stop_open=True)))
    manual=format_state(packet('WAIT_DESTINATION', lift_cycle=dict(auto_exit_after_stop_open=False)))
    assert '新しい開扉確認待ち' in auto['reason'] and '自動退出' in auto['reason']
    assert '目的階の明示確認待ち' in manual['reason']


def test_map_switch_shows_stage_and_actual_blocking_condition():
    view=format_state(packet('SWITCHING_MAP', map_switch_stage='SETTLE',
                            exit_map_wait_reasons=['TF_UNAVAILABLE'], exit_map_yaml_path='/maps/atc6.yaml'))
    assert '退出停止後' in view['title'] and 'TF' in view['details']
    assert '受信できません' in view['reason'] and 'atc6.yaml' in view['details']


def test_safety_stop_is_not_misrepresented_as_progress_or_completion():
    view=format_state(packet('STOP_LATCHED', safety=dict(reason='LIFT_MOVED_AFTER_STOP')))
    assert view['level']=='error' and view['step'] is None
    assert '再移動' in view['reason']


def test_finished_failure_does_not_mark_the_journey_complete():
    bad=format_state(packet('FINISHED', finished=True, waypoint_cycle_result='NG_NAV_FAILED_OUTSIDE'))
    unknown=format_state(packet('FINISHED', finished=True))
    good=format_state(packet('FINISHED', finished=True, waypoint_cycle_result='GOAL_REACHED',
                            normal_profile_ready=True, map_switch_enabled=True, map_switched=True))
    assert bad['step'] is None and bad['level']=='error'
    assert unknown['step'] is None
    assert good['step']==9 and good['level']=='ok'


def test_stale_state_remains_visible_as_last_known_and_status_cannot_refresh_it():
    m=ProgressMonitor()
    m.observe_state(packet('ENTERING'), now=10)
    m.observe_status('進入中です', now=14)
    view=m.view(now=14)
    assert not view['fresh'] and view['level']=='idle'
    assert '更新が停止' in view['title'] and '入室中' in view['reason']
    assert view['status']=='進入中です'


def test_duplicate_or_reordered_state_cannot_refresh_freshness():
    m=ProgressMonitor()
    assert m.observe_state(packet('WAIT_CLOSE', sequence=3), now=1)
    assert not m.observe_state(packet('ENTERING', sequence=2), now=3)
    assert not m.observe_state(packet('WAIT_CLOSE', sequence=3), now=5)
    assert m.received==1 and not m.fresh(5)
    assert m.state['phase']=='WAIT_CLOSE'


def test_new_session_clears_previous_stages_history_and_explanation():
    m=ProgressMonitor()
    m.observe_state(packet('EXITING', sequence=50), now=10)
    m.observe_status('退出中', now=10)
    m.observe_state(packet('WAIT_START', session='run-b'), now=11)
    assert m.seen=={0} and len(m.history)==1 and m.status==''


def test_retry_records_only_observed_stages_without_inventing_completed_steps():
    m=ProgressMonitor()
    for i,phase in enumerate(('WAIT_SKIP_CLOSE','WAIT_SKIP_OPEN','WAIT_INITIAL_OPEN','ENTERING')):
        m.observe_state(packet(phase, sequence=i), now=i)
    assert m.seen=={1,2}
    assert len(m.history)==4 and m.view(now=3)['step']==2


@pytest.mark.parametrize('value', ['bad', '[]', {}, {'phase':None}, {'phase':'WAIT_CLOSE','safety':[]},
                                  {'phase':'WAIT_CLOSE','state_sequence':True}])
def test_malformed_input_does_not_replace_last_good_state(value):
    m=ProgressMonitor();m.observe_state(packet('WAIT_CLOSE'), now=1)
    assert not m.observe_state(value, now=2)
    assert m.received==1


def test_status_only_reports_that_the_stage_is_still_unconfirmed():
    m=ProgressMonitor();m.observe_status('ドアが開くまで待機', now=1)
    view=m.view(now=1)
    assert not view['fresh'] and view['step'] is None
    assert '受信していません' in view['title']
    assert view['status']=='ドアが開くまで待機'


def test_stream_protocol_rejects_non_state_json():
    assert state_packet('bad') is None
    assert state_packet('[]') is None
    assert state_packet(json.dumps({'phase':'WAIT_EXIT_STOP'}))['value']['phase']=='WAIT_EXIT_STOP'
