"""Exercise playback lifecycle without opening audio hardware or ROS nodes."""
import threading
import time
from unittest.mock import Mock

import pytest

from elevator_space_navigation.voice_announcements import VoiceAnnouncements, door_progress_event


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
