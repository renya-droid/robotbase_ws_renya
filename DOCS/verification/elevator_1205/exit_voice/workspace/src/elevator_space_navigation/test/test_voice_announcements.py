"""Exercise playback lifecycle without opening audio hardware or ROS nodes."""
import threading
import time
from unittest.mock import Mock

import pytest

from elevator_space_navigation.voice_announcements import VoiceAnnouncements, door_progress_event


@pytest.mark.parametrize('passage_enabled, accepted, expected', [
    (True, True, 'exit_clear_way'),
    (True, False, None),
    (False, True, 'exit'),
])
def test_exit_goal_uses_profile_departure_voice(passage_enabled, accepted, expected):
    from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff

    owner = Mock()
    owner.research_record = None
    owner.exit_passage_enabled = passage_enabled
    owner.submit_navigation.return_value = accepted
    assert ElevatorEntryMapDiff.send_nav_goal(owner, 1., 2., mode='force_exit') is accepted
    if expected is None:
        owner.announce.assert_not_called()
    else:
        owner.announce.assert_called_once_with(expected)


@pytest.mark.parametrize(('phase', 'changes', 'expected'), [
    ('WAIT_START', {}, None),
    ('WAIT_START', {'waypoint_cycle_armed': True}, 'door_detecting'),
    ('WAIT_START', {'auto_start_on_closed': True}, 'door_detecting'),
    ('WAIT_ARRIVAL', {}, 'door_detecting'),
    ('WAIT_START', {'waypoint_cycle_armed': True, 'auto_start_consumed': True}, None),
    ('WAIT_INITIAL_OPEN', {}, 'door_detecting'),
    ('WAIT_INITIAL_OPEN', {'door_open_fresh': True}, 'observing'),
    ('WAIT_INITIAL_OPEN', {'door_open_fresh': True, 'inputs_valid': False}, 'door_detecting'),
    ('WAIT_SKIP_CLOSE', {}, None),
    ('WAIT_SKIP_OPEN', {}, None),
    ('WAIT_CLOSE', {}, 'door_detecting'),
    ('WAIT_DESTINATION', {}, 'door_detecting'),
    ('WAIT_REOPEN', {'door_open_fresh': True}, None),
    ('WAIT_LIFT_START', {}, None),
    ('WAIT_CLOSE', {'active': False}, None),
])
def test_door_progress_event_follows_waiting_phase(phase, changes, expected):
    state = dict(active=True, entry_enabled=True, auto_start_consumed=False,
                 auto_start_on_closed=False, waypoint_cycle_armed=False,
                 door_open_fresh=False, inputs_valid=True)
    state.update(changes)
    assert door_progress_event(phase, **state) == expected


@pytest.mark.parametrize(('phase', 'door', 'changes', 'expected'), [
    ('WAIT_DESTINATION', 'BLOCKED', {}, 'door_not_visible'),
    ('WAIT_DESTINATION', 'UNKNOWN', {}, 'door_not_visible'),
    ('WAIT_REOPEN', 'BLOCKED', {}, 'door_not_visible'),
    ('WAIT_REOPEN', 'UNKNOWN', {}, 'door_not_visible'),
    ('WAIT_REOPEN', 'OPEN', {'door_open_fresh': True}, None),
    ('WAIT_REOPEN', 'CLOSED', {}, 'door_detecting'),
    ('WAIT_REOPEN', 'OPEN', {'door_open_fresh': True, 'inputs_valid': False}, 'door_not_visible'),
    ('WAIT_REOPEN', 'UNKNOWN', {'exit_door_not_visible_enabled': False}, 'door_detecting'),
    ('WAIT_REOPEN', 'UNKNOWN', {'active': False}, None),
    ('WAIT_REOPEN', 'UNKNOWN', {'entry_enabled': False}, None),
    ('WAIT_INITIAL_OPEN', 'BLOCKED', {}, 'door_detecting'),
    ('WAIT_CLOSE', 'BLOCKED', {}, 'door_detecting'),
    ('WAIT_BOARD_STOP', 'UNKNOWN', {}, None),
    ('WAIT_LIFT_START', 'UNKNOWN', {}, None),
    ('WAIT_LIFT_STOP', 'UNKNOWN', {}, None),
    ('EXITING', 'UNKNOWN', {}, None),
    ('WAIT_EXIT_STOP', 'UNKNOWN', {}, None),
])
def test_exit_unseen_prompt_only_during_exit_wait(phase, door, changes, expected):
    state = dict(active=True, entry_enabled=True, auto_start_consumed=False,
                 auto_start_on_closed=False, waypoint_cycle_armed=False,
                 door_open_fresh=False, inputs_valid=True, door_state=door,
                 exit_door_not_visible_enabled=True)
    state.update(changes)
    assert door_progress_event(phase, **state) == expected


@pytest.mark.parametrize('missing', ['blocked', 'unknown', 'door_outage', 'invalid_source', 'inputs'])
def test_entry_telemetry_selects_downloaded_voice_and_stops_when_open_returns(monkeypatch, missing):
    from std_msgs.msg import String
    from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
    from test_motion_watchdog import Harness

    h = Harness(monkeypatch)
    h.dynamic_costmap_profile = False
    h.voice = Mock()
    h.voice_exit_door_not_visible_enabled = True
    h.operation_phase = 'WAIT_REOPEN'
    h.auto_start_consumed = h.auto_start_on_closed = h.waypoint_cycle_armed = False
    h.stop_progress_repeat = lambda: ElevatorEntryMapDiff.stop_progress_repeat(h)
    h.door_state_callback(String(data='OPEN,confirmed_open=1,inputs_valid=1'))
    if missing == 'blocked':
        h.door_state_callback(String(data='BLOCKED,confirmed_open=0,inputs_valid=1'))
    elif missing == 'unknown':
        h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    elif missing == 'door_outage':
        h.last_door_state_time = h.now-2.
    elif missing == 'invalid_source':
        h.door_source_valid = False
    else:
        h.inputs_valid = lambda: False
    h.publish_entry_state()
    h.voice.repeat.assert_called_once_with('door_not_visible', interval=12.)
    assert not h.nav_client.sent and not h.cmd_vel_pub.messages

    # Returning OPEN stops the repeat; the announcer never grants an exit.
    h.fresh()
    if missing == 'inputs': h.inputs_valid = lambda: True
    h.door_state_callback(String(data='OPEN,confirmed_open=1,inputs_valid=1'))
    h.publish_entry_state()
    h.voice.stop_repeat.assert_called_once()
    assert h.operation_phase == 'WAIT_REOPEN' and not h.nav_client.sent

    # An emergency stop suppresses the prompt even if the door is lost again.
    h.voice.reset_mock()
    h.stop_active = True
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    h.publish_entry_state()
    h.voice.repeat.assert_not_called()
    h.voice.stop_repeat.assert_called_once()


def test_interrupt_deduplicate_reset_and_close(tmp_path, monkeypatch):
    for event in ('enter', 'exit'):
        (tmp_path / (event + '.wav')).touch()
    started = threading.Semaphore(0)
    stopped = threading.Semaphore(0)
    calls = []

    def spawn(args, **kwargs):
        process = Mock(returncode=0)
        process.poll.return_value = None

        def terminate():
            process.poll.return_value = 0
            stopped.release()

        process.terminate.side_effect = terminate
        calls.append(args)
        started.release()
        return process

    monkeypatch.setattr('elevator_space_navigation.voice_announcements.subprocess.Popen', spawn)
    voice = VoiceAnnouncements(tmp_path, Mock(), device='test-device')
    try:
        voice.say('enter')
        assert started.acquire(timeout=1)
        voice.say('enter')
        voice.say('exit')
        assert stopped.acquire(timeout=1)
        assert started.acquire(timeout=1)
        assert len(calls) == 2
        assert calls[0] == ['aplay', '-q', '-D', 'test-device', str(tmp_path / 'enter.wav')]
        voice.cancel(reset=True)
        assert stopped.acquire(timeout=1)
        voice.say('enter')
        assert started.acquire(timeout=1)
    finally:
        voice.close()
    assert stopped.acquire(timeout=1)
    assert not voice._thread.is_alive()


def test_missing_player_reports_error_and_worker_survives(tmp_path, monkeypatch):
    (tmp_path / 'enter.wav').touch()
    reported = threading.Event()
    logger = Mock()
    logger.warning.side_effect = lambda message: reported.set()
    monkeypatch.setattr('elevator_space_navigation.voice_announcements.subprocess.Popen',
                        Mock(side_effect=FileNotFoundError('aplay')))
    voice = VoiceAnnouncements(tmp_path, logger)
    try:
        voice.say('enter')
        assert reported.wait(timeout=1)
        assert voice._thread.is_alive()
    finally:
        voice.close()


def test_disabled_does_not_start_worker(tmp_path):
    voice = VoiceAnnouncements(tmp_path, Mock(), enabled=False)
    voice.say('enter')
    voice.close()
    assert voice._thread is None


def test_progress_repeats_and_stops_on_state_change(tmp_path, monkeypatch):
    for event in ('observing', 'enter'):
        (tmp_path / (event + '.wav')).touch()
    started = threading.Semaphore(0)
    calls = []

    def spawn(args, **kwargs):
        calls.append(args[-1])
        started.release()
        return Mock(returncode=0, poll=Mock(return_value=0))

    monkeypatch.setattr('elevator_space_navigation.voice_announcements.subprocess.Popen', spawn)
    voice = VoiceAnnouncements(tmp_path, Mock())
    try:
        voice.repeat('observing', interval=0.04)
        assert started.acquire(timeout=1)
        assert started.acquire(timeout=1)
        assert calls[:2] == [str(tmp_path / 'observing.wav')] * 2

        voice.stop_repeat()
        time.sleep(0.15)
        count = len(calls)
        time.sleep(0.12)
        assert len(calls) == count

        voice.repeat('observing', interval=0.04)
        assert started.acquire(timeout=1)
        voice.say('enter')
        assert started.acquire(timeout=1)
        assert calls[-1] == str(tmp_path / 'enter.wav')
        count = len(calls)
        time.sleep(0.12)
        assert len(calls) == count
    finally:
        voice.close()
