"""Exercise actual Qt widgets offscreen; all process/ROS starts are disabled."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
import shlex

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import pytest
from PySide6.QtWidgets import QApplication
from PySide6.QtTest import QTest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
spec=importlib.util.spec_from_file_location('status_gui_under_test',ROOT/'elevator_control_gui.py')
gui=importlib.util.module_from_spec(spec);spec.loader.exec_module(gui)


@pytest.fixture
def window(monkeypatch):
    app=QApplication.instance() or QApplication([])
    monkeypatch.setenv('ELEVATOR_PROFILE','nakanoshima')
    monkeypatch.setattr(gui.ElevatorControl,'save_rviz_profile',staticmethod(lambda _: None))
    monkeypatch.setattr(gui.ElevatorControl,'check',lambda _: None)
    monkeypatch.setattr(gui.ElevatorControl,'poll',lambda _: None)
    w=gui.ElevatorControl()
    w.poll_timer.stop()
    app.processEvents()
    yield w
    w.close()
    app.processEvents()


def state(phase, seq=1, **kw):
    return dict(type='state',value=dict(phase=phase,state_sequence=seq,session_id='test',**kw))


def test_live_packet_updates_phase_explanation_and_history(window):
    window.accept_status_packet(state('WAIT_CLOSE',door='BLOCKED',
        lift_cycle=dict(reason='WAIT_CLOSED_DOOR'),safety=dict(doorway_region='INSIDE')))
    window.accept_status_packet(dict(type='status',value='閉扉の連続確認を待っています'))
    assert '閉扉確認待ち' in window.progress_title.text()
    assert '【現在】閉扉確認' in window.progress_steps.text()
    assert '閉扉の連続確認' in window.status.text()
    assert 'WAIT_CLOSE' in window.status_history.toPlainText()
    assert window.status_process is None and not window.processes


def test_stale_state_disables_manual_approval_and_removes_current_marker(window):
    window.auto_exit=False
    window.accept_status_packet(state('WAIT_DESTINATION',lift_cycle=dict(auto_exit_after_stop_open=False)))
    assert window.confirm_floor_button.isEnabled()
    window.progress.received=time.monotonic()-4
    window.render_progress()
    assert not window.confirm_floor_button.isEnabled()
    assert '更新が停止' in window.progress_title.text()
    assert '【現在】' not in window.progress_steps.text()
    assert '【最終受信】' in window.progress_steps.text()


def test_safety_stop_is_visible_with_reason_and_does_not_create_motion_processes(window):
    window.accept_status_packet(state('STOP_LATCHED',safety=dict(reason='LIFT_WAIT_TIMEOUT')))
    assert '安全停止' in window.progress_title.text()
    assert '制限時間' in window.progress_reason.text()
    assert not window.processes


def test_profile_change_clears_previous_live_state_and_history(window):
    window.accept_status_packet(state('WAIT_CLOSE'))
    window.profile_selector.setEnabled(True)
    window.profile_selector.setCurrentText('current')
    window.render_progress()
    assert window.live_state is None and not window.progress.history
    assert window.last_update=='未受信'
    assert '受信していません' in window.progress_title.text()


def test_terminated_reader_does_not_close_or_stop_the_control(window):
    class Reader:
        def state(self):return gui.QProcess.Running
        def terminate(self):self.terminated=True
        def waitForFinished(self, timeout):return True
    reader=Reader();window.status_process=reader
    window.stop_status_watch()
    assert reader.terminated and window.status_process is None
    assert not window.processes


def test_stream_reader_handles_fragmented_utf8_json_and_multiple_packets(window, monkeypatch):
    raw=(json.dumps(state('WAIT_EXIT_STOP',status='車体全体の退出・停止を確認中'),ensure_ascii=False)+'\n'
         +json.dumps(dict(type='status',value='退出後の停止を確認しています'),ensure_ascii=False)+'\n').encode()
    script='import os,time; data='+repr(raw)+'; os.write(1,b"startup noise\\n"); os.write(1,data[:53]); time.sleep(.03); os.write(1,data[53:]); time.sleep(.05)'
    monkeypatch.setattr(window,'command',lambda _: 'exec /usr/bin/python3 -u -c '+shlex.quote(script))
    window.start_status_watch()
    deadline=time.monotonic()+3
    while window.status_process is not None and time.monotonic()<deadline:
        QTest.qWait(10)
    assert window.status_process is None
    assert '退出・停止を確認中' in window.progress_title.text()
    assert '退出後の停止を確認しています' in window.latest_status.text()
    assert 'WAIT_EXIT_STOP' in window.status_history.toPlainText()
    assert not window.processes
