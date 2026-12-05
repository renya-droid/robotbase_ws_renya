"""Departure is held for a blocked passage and resumes only with new evidence."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.exit_passage import ExitPassage, exit_blockers


def test_corridor_classifies_both_sides_and_door_panel_separately():
    points = [(0., .65), (.1, .23), (0., -.5), (.55, -.4), (0., -1.8)]
    assert exit_blockers(points, start=(.03, 1.2), goal=(0., -1.2), door_width=1.14,
                         half_width=.4, end_margin=.3, inner_plane=.24) == {
        'inside': 1, 'doorway': 1, 'outside': 1,
    }


class ExitOwner(ExitPassage):
    def __init__(self):
        self.reset_exit_passage()
        self.exit_passage_enabled = True
        self.stop_active = self.shutdown_requested = self.operation_finished = False
        self.doorway_region = lambda: 'INSIDE'
        self.lift_cycle = NS(phase='READY_EXIT', packet_state='STOPPED_ESTIMATED',
                             fresh=lambda *_:True, stop_confirmed_ros=10.)
        self.lift_body_stopped = lambda *_:True
        self.now = 12.
        self.scan_stamp = 11.9
        self.lift_times = lambda: (self.now, self.now)
        self.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(self.now*1e9)))
        self.get_door_state = lambda: self.door
        self.door = ('OPEN', True, False, {'open':70})
        self.obstacles = {'inside':0,'outside':0,'doorway':0}
        self.exit_passage_observation = lambda: (self.obstacles,self.scan_stamp)
        self.voice = Mock()
        self.safety_event = Mock()
        self.publish_status = Mock()
        self.force_exit_elevator = Mock()
        self.door_reopen_wait_start_time = None
        self.door_reopen_confirmed_at = 10.
        self.door_reopen_settle_sec = 3.
        self.door_reopen_wait_timeout_sec = 0.
        self.exit_path_retry_due = None
        self.hold_door_open_during_exit = False
        self.prepare_navigation_after_elevator_move = lambda *_:True

    def tick(self, seconds=.5):
        self.now += seconds
        self.scan_stamp = self.now - .1
        ElevatorEntryMapDiff.wait_for_door_reopen_and_exit(self)


@pytest.mark.parametrize('side,label',[('inside','かご内'),('outside','廊下側')])
def test_voice_and_wait_for_blocker_even_with_door_confirmed_open(side,label):
    h = ExitOwner()
    h.obstacles[side] = 4
    h.tick(2.)
    h.force_exit_elevator.assert_not_called()
    h.voice.repeat.assert_called_with('exit_clear_way', interval=12.)
    assert label in h.publish_status.call_args.args[0]
    h.obstacles[side] = 0
    h.tick()
    h.force_exit_elevator.assert_not_called()
    h.voice.stop_repeat.assert_called_once()
    h.tick()
    h.force_exit_elevator.assert_called_once()


def test_partial_open_with_landing_blocker_prompts_but_never_dispatches():
    h = ExitOwner()
    h.door = ('BLOCKED', False, False, {'open':22})
    h.obstacles['outside'] = 12
    h.tick(4.)
    h.voice.repeat.assert_called_with('exit_clear_way', interval=12.)
    h.force_exit_elevator.assert_not_called()
    h.obstacles['outside'] = 0
    h.tick(5.)
    h.force_exit_elevator.assert_not_called()


def test_doorway_reflections_alone_do_not_trigger_request_to_make_way():
    h = ExitOwner()
    h.door = ('BLOCKED', False, False, {'open':56})
    h.obstacles['doorway'] = 38
    h.tick(4.)
    h.voice.repeat.assert_not_called()
    h.force_exit_elevator.assert_not_called()


@pytest.mark.parametrize('state',['MOTION_STARTED','SAME_SCAN','MISSING_SCAN','PRE_STOP_SCAN'])
def test_insufficient_evidence_cannot_send_exit(state):
    h = ExitOwner()
    assert not h.exit_passage_ready()
    h.now += .7
    if state == 'MOTION_STARTED':
        h.lift_cycle.packet_state = 'UP_ACCELERATING_ESTIMATED'
    elif state == 'MISSING_SCAN':
        def missing():
            raise ValueError('HOKUYO_MISSING')
        h.exit_passage_observation = missing
    elif state == 'PRE_STOP_SCAN':
        h.scan_stamp = 9.
    assert not h.exit_passage_ready()
    h.voice.repeat.assert_not_called()
