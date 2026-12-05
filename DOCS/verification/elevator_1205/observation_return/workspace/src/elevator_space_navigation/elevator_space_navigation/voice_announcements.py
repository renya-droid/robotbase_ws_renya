"""Best-effort WAV playback outside ROS callbacks; latest announcement wins."""
from pathlib import Path
import subprocess
import threading
import time


def door_progress_event(phase, *, active, entry_enabled, auto_start_consumed,
                        auto_start_on_closed, waypoint_cycle_armed,
                        door_open_fresh, inputs_valid, door_state='UNKNOWN',
                        exit_door_not_visible_enabled=False):
    """Choose the progress prompt only while a door transition is pending."""
    if not active:
        return None
    if phase == 'WAIT_START':
        return ('door_detecting' if not auto_start_consumed and
                (auto_start_on_closed or waypoint_cycle_armed) else None)
    if phase == 'WAIT_ARRIVAL':
        return 'door_detecting'
    if not entry_enabled:
        return None
    if phase == 'WAIT_INITIAL_OPEN':
        return 'observing' if door_open_fresh and inputs_valid else 'door_detecting'
    # Let the no_entry result finish before any progress prompt can replace it.
    if phase in ('WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN'):
        return None
    if phase in ('WAIT_CLOSE', 'WAIT_DESTINATION', 'WAIT_REOPEN'):
        if (exit_door_not_visible_enabled and phase in ('WAIT_DESTINATION', 'WAIT_REOPEN')
                and (door_state in ('BLOCKED', 'UNKNOWN') or not inputs_valid)):
            return 'door_not_visible'
        if door_open_fresh and phase in ('WAIT_DESTINATION', 'WAIT_REOPEN'):
            return None
        return 'door_detecting'
    return None


class VoiceAnnouncements:
    def __init__(self, directory, logger, enabled=True, device='default'):
        self.directory = Path(directory)
        self.logger = logger
        self.device = device
        self.enabled = enabled
        self._condition = threading.Condition()
        self._pending = None
        self._revision = 0
        self._closed = False
        self._seen = set()
        self._repeat_event = None
        self._repeat_interval = 3.5
        self._thread = None
        if enabled:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def say(self, event):
        if not self.enabled:
            return
        with self._condition:
            if self._closed or event == self._repeat_event:
                return
            if event in self._seen and self._repeat_event is None:
                return
            # A new announcement ends an ongoing progress message immediately.
            self._repeat_event = None
            if event in self._seen:
                self._pending = None
                self._revision += 1
                self._condition.notify()
                return
            self._seen.add(event)
            self._pending = event
            self._revision += 1
            self._condition.notify()

    def repeat(self, event, interval=3.5):
        """Repeat a progress WAV until stopped or replaced by a result."""
        if not self.enabled:
            return
        if interval <= 0:
            raise ValueError('repeat interval must be positive')
        with self._condition:
            if self._closed or self._repeat_event == event:
                return
            self._repeat_event = event
            self._repeat_interval = interval
            self._pending = event
            self._revision += 1
            self._condition.notify()

    def stop_repeat(self):
        with self._condition:
            if self._repeat_event is None:
                return
            event = self._repeat_event
            self._repeat_event = None
            if self._pending == event:
                self._pending = None
            self._revision += 1
            self._condition.notify()

    def cancel(self, reset=False):
        with self._condition:
            self._repeat_event = None
            self._pending = None
            self._revision += 1
            if reset:
                self._seen.clear()
            self._condition.notify()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    @staticmethod
    def _stop(process):
        if process is not None:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=0.3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=0.3)
            else:
                process.wait()

    def _run(self):
        process = None
        revision = 0
        repeat_at = None

        def play(event):
            path = self.directory / (event + '.wav')
            try:
                if not path.is_file():
                    raise FileNotFoundError(str(path))
                return subprocess.Popen(
                    ['aplay', '-q', '-D', self.device, str(path)],
                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL)
            except OSError as exc:
                self.logger.warning('音声を再生できません: ' + str(exc))
                with self._condition:
                    if self._repeat_event == event:
                        self._repeat_event = None
                return None

        try:
            while True:
                with self._condition:
                    self._condition.wait_for(
                        lambda: self._closed or self._revision != revision,
                        timeout=0.1)
                    if self._closed:
                        break
                    changed = self._revision != revision
                    revision = self._revision
                    event = self._pending if changed else None
                    self._pending = None
                    repeat_event = self._repeat_event
                    repeat_interval = self._repeat_interval
                if changed:
                    self._stop(process)
                    process = None
                    repeat_at = None
                    if event is not None:
                        process = play(event)
                        if event == repeat_event and process is not None:
                            repeat_at = time.monotonic() + repeat_interval
                if process is not None and process.poll() is not None:
                    if process.returncode != 0:
                        self.logger.warning('音声再生に失敗しました。出力デバイスを確認してください')
                    process.wait()
                    process = None
                if process is None and not changed:
                    with self._condition:
                        repeat_event = self._repeat_event
                        repeat_interval = self._repeat_interval
                    if repeat_event is not None and repeat_at is not None and time.monotonic() >= repeat_at:
                        process = play(repeat_event)
                        repeat_at = time.monotonic() + repeat_interval if process is not None else None
        finally:
            self._stop(process)
