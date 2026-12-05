import json
import threading
from types import SimpleNamespace as NS

import pytest
import yaml
from pathlib import Path

from elevator_space_navigation.lift_cycle import LiftCycle
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff


class Journey:
    def __init__(self, close_initial=True, **kwargs):
        self.gate = LiftCycle(**kwargs)
        self.now = 10.
        self.seq = 0
        self.gate.arm(self.now, self.now)
        if close_initial:
            self.gate.tick(self.now, self.now, closed=True)

    def packet(self, state):
        self.seq += 1
        return dict(schema=1, monitor_id='monitor', generation=1, frame_id='imu',
                    sequence=self.seq, sample_sequence=self.seq, sample_stamp_ros=self.now,
                    sample_age_seconds=0., calibrated=True, state=state)

    def feed(self, state, duration=.2):
        for _ in range(round(duration/.1)):
            self.now += .1
            self.gate.receive(self.packet(state), self.now, self.now)
            self.gate.tick(self.now, self.now)

    def arrival(self, direction='UP'):
        self.feed('STOPPED_ESTIMATED')
        self.feed(f'{direction}_ACCELERATING_ESTIMATED', 1.)
        self.feed(f'{direction}_CRUISING_ESTIMATED', 3.)
        self.feed(f'{direction}_BRAKING_ESTIMATED', 1.)
        self.feed('STOPPED_ESTIMATED', 1.3)
        assert self.gate.phase == 'WAIT_DESTINATION'

    def confirm(self, **changes):
        p=dict(operation_id=self.gate.operation_id, leg_id=self.gate.leg_id,
               arrival_id=self.gate.arrival_id, confirmed=True, stamp_ros=self.now)
        p.update(changes)
        return self.gate.confirm(p,self.now,self.now)


@pytest.mark.parametrize('direction', ['UP','DOWN'])
def test_arrival_needs_separate_floor_confirmation(direction):
    j=Journey();j.arrival(direction)
    assert not j.gate.can_exit(j.now,j.now)
    assert j.confirm()
    assert j.gate.can_exit(j.now,j.now)


def test_zero_acceleration_cruise_does_not_arrive():
    j=Journey();j.feed('STOPPED_ESTIMATED');j.feed('UP_ACCELERATING_ESTIMATED',1.)
    j.feed('UP_CRUISING_ESTIMATED',20.)
    assert j.gate.phase=='WAIT_LIFT_STOP'
    assert not j.confirm()


def test_no_movement_reopening_waits_for_next_closure():
    j=Journey();j.feed('STOPPED_ESTIMATED')
    j.gate.tick(j.now,j.now,opened=True)
    assert j.gate.phase=='WAIT_CLOSE'
    j.feed('STOPPED_ESTIMATED',2.)
    j.gate.tick(j.now,j.now,closed=True)
    assert j.gate.leg_id==2
    j.arrival();assert j.confirm()


def test_intermediate_floor_and_old_confirmation_are_rejected():
    j=Journey();j.arrival()
    old=dict(operation_id=j.gate.operation_id,leg_id=j.gate.leg_id,
             arrival_id=j.gate.arrival_id,confirmed=True,stamp_ros=j.now)
    assert j.confirm()
    j.gate.tick(j.now,j.now,opened=True)
    j.gate.tick(j.now,j.now,closed=True)
    assert not j.gate.confirm(old,j.now,j.now)
    j.arrival('DOWN')
    old['stamp_ros']=j.now
    assert not j.gate.confirm(old,j.now,j.now)
    assert not j.gate.can_exit(j.now,j.now)
    assert j.confirm()


@pytest.mark.parametrize('field,value', [('operation_id','old'),('arrival_id','old'),
    ('leg_id',True),('leg_id',0),('confirmed',1),('stamp_ros',0.),('stamp_ros',float('nan'))])
def test_invalid_floor_confirmation(field,value):
    j=Journey();j.arrival();assert not j.confirm(**{field:value})


@pytest.mark.parametrize('state',['UNKNOWN','IMU_TIMEOUT','INVALID_IMU','CALIBRATING'])
def test_indeterminate_latches_fault_and_never_recovers_automatically(state):
    j=Journey();j.feed(state)
    assert j.gate.phase=='FAULT'
    j.feed('STOPPED_ESTIMATED',3.)
    assert j.gate.phase=='FAULT'


def test_old_and_duplicate_imu_cannot_refresh_watchdog():
    j=Journey();p=j.packet('STOPPED_ESTIMATED')
    assert not j.gate.receive(p,j.now,j.now) # before arming boundary
    j.feed('STOPPED_ESTIMATED');p=j.packet('STOPPED_ESTIMATED')
    j.gate.receive(p,j.now,j.now)
    last=j.gate.last_received
    for _ in range(20):
        j.now+=.1
        j.gate.receive(p,j.now,j.now)
        j.gate.tick(j.now,j.now)
    assert j.gate.last_received==last
    assert j.gate.phase=='FAULT'


@pytest.mark.parametrize('changes',[{'monitor_id':'restart'},{'generation':2},
    {'frame_id':'changed'},{'sample_stamp_ros':999.},{'calibrated':False},
    {'state':[]},{'sequence':True}])
def test_protocol_faults(changes):
    j=Journey();j.feed('STOPPED_ESTIMATED');j.now+=.1
    p=j.packet('STOPPED_ESTIMATED');p.update(changes)
    j.gate.receive(p,j.now,j.now)
    assert j.gate.phase=='FAULT'


def test_short_motion_and_stop_without_braking_do_not_arrive():
    j=Journey();j.feed('STOPPED_ESTIMATED');j.feed('UP_ACCELERATING_ESTIMATED')
    j.feed('UP_BRAKING_ESTIMATED');j.feed('STOPPED_ESTIMATED')
    assert j.gate.phase=='FAULT'
    j=Journey();j.feed('STOPPED_ESTIMATED');j.feed('DOWN_ACCELERATING_ESTIMATED',3.)
    j.feed('STOPPED_ESTIMATED');assert j.gate.phase=='FAULT'


def test_timeout_is_failure_not_arrival():
    j=Journey(wait_timeout=2.);j.feed('STOPPED_ESTIMATED',2.5)
    assert j.gate.phase=='FAULT' and j.gate.reason=='LIFT_WAIT_TIMEOUT'
    assert not j.confirm()


def test_motion_after_confirmed_stop_invalidates_authorization():
    j=Journey();j.arrival();j.confirm();j.feed('UP_ACCELERATING_ESTIMATED')
    assert j.gate.phase=='FAULT' and not j.gate.can_exit(j.now,j.now)


def test_braking_followed_by_cruise_needs_new_braking():
    j=Journey();j.feed('STOPPED_ESTIMATED');j.feed('UP_ACCELERATING_ESTIMATED',1.)
    j.feed('UP_BRAKING_ESTIMATED',1.);j.feed('UP_CRUISING_ESTIMATED',3.)
    j.feed('STOPPED_ESTIMATED');assert j.gate.phase=='FAULT'


def test_initial_missing_imu_and_clock_reversal_are_failures():
    j=Journey();j.gate.tick(j.now+2,j.now+2)
    assert j.gate.reason=='LIFT_IMU_MISSING'
    j=Journey();j.gate.tick(j.now+.1,j.now-1)
    assert j.gate.reason=='LIFT_CLOCK_REVERSED'


def test_fresh_packet_after_gap_cannot_erase_interruption():
    j=Journey();j.feed('STOPPED_ESTIMATED');j.now+=2.
    j.gate.receive(j.packet('STOPPED_ESTIMATED'),j.now,j.now)
    assert j.gate.reason=='LIFT_IMU_SAMPLE_GAP'


def test_door_open_during_movement_and_preclosure_motion_fail_closed():
    j=Journey();j.feed('STOPPED_ESTIMATED');j.feed('DOWN_ACCELERATING_ESTIMATED',1.)
    j.gate.tick(j.now,j.now,opened=True)
    assert j.gate.reason=='DOOR_OPEN_DURING_LIFT_MOTION'
    j=Journey();j.feed('UP_CRUISING_ESTIMATED')
    assert j.gate.reason=='LIFT_MOTION_WITHOUT_NEW_BASELINE'


def test_new_boarding_invalidates_all_previous_evidence():
    j=Journey();j.arrival();j.confirm();old=j.gate.operation_id
    j.gate.arm(j.now,j.now)
    assert old!=j.gate.operation_id and not j.confirm()


def test_enabled_force_exit_and_async_submit_are_both_gated():
    statuses=[]
    class Parent:
        def submit_navigation(self,*args):
            raise AssertionError('unauthorized goal sent')
    class Owner(LiftCycleLink, Parent):
        pass
    n=Owner();n.motion_lock=threading.RLock();n.lift_cycle_enabled=True
    n.lift_cycle=LiftCycle();n.lift_times=lambda:(10.,10.);n.publish_status=statuses.append
    ElevatorEntryMapDiff.force_exit_elevator(n)
    assert not n.submit_navigation(0,0,'force_exit') and len(statuses)==2


def test_field_confirmation_requires_human_source():
    from std_msgs.msg import String
    j=Journey(exit_door_after_stop=True);j.arrival()
    n=LiftCycleLink();n.motion_lock=threading.RLock();n.stop_active=False
    n.lift_require_human_destination=True;n.lift_cycle=j.gate;n.lift_times=lambda:(j.now,j.now)
    n.safety_event=lambda *args,**kwargs:None
    packet=dict(operation_id=j.gate.operation_id,leg_id=j.gate.leg_id,arrival_id=j.gate.arrival_id,
                confirmed=True,stamp_ros=j.now,source='automatic')
    n.lift_floor_callback(String(data=json.dumps(packet)))
    assert not j.gate.confirmed
    packet['source']='human_operator';n.lift_floor_callback(String(data=json.dumps(packet)))
    assert j.gate.confirmed


def test_intermediate_open_without_confirmation_does_not_authorize_destination():
    j=Journey(exit_door_after_stop=True);j.arrival();j.now+=.1
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='WAIT_DESTINATION' and not j.gate.can_exit(j.now,j.now)
    old_id=j.gate.arrival_id
    j.gate.tick(j.now,j.now,closed=True,door_observed_at=j.now)
    assert j.gate.phase=='WAIT_LIFT_START' and j.gate.arrival_id==''
    j.arrival('DOWN')
    assert not j.confirm(arrival_id=old_id)


def test_actual_profiles_do_not_enable_lift_cycle():
    root=Path(__file__).resolve().parents[3]
    for p in (root/'elevator_entry_nuc_bundle/config').glob('*.yaml'):
        ep=yaml.safe_load(p.read_text()).get('elevator_entry_map_diff',{}).get('ros__parameters',{})
        assert not ep.get('lift_cycle_enabled',False)


@pytest.mark.parametrize('region,quiet,age,finished',[
    ('STRADDLING',True,0.,False), ('OUTSIDE',False,0.,False),
    ('OUTSIDE',True,1.,False), ('OUTSIDE',True,0.,True)])
def test_nav_success_is_not_whole_body_exit_and_stop(region,quiet,age,finished):
    j=Journey();j.arrival();j.confirm()
    class Owner(LiftCycleLink):
        pass
    n=Owner();n.motion_lock=threading.RLock();n.stop_active=False;n.lift_cycle=j.gate
    n.lift_startup_snapshot=lambda:dict(ready=False)
    n.lift_times=lambda:(j.now,j.now);n.operation_phase='WAIT_EXIT_STOP'
    n.lift_exit_wait_at=j.now;n.lift_wait_timeout_sec=120.
    n.get_door_state=lambda:('OPEN',True,False,{})
    n.inputs_valid=lambda:True;n.doorway_region=lambda:region
    n.lift_body_stop_hold_sec=.5;n.lift_body_received=j.now-age;n.lift_body_stamp=j.now-age
    n.lift_body_lock=threading.RLock()
    n.lift_body_quiet_at=j.now-1 if quiet else None
    n.switch_map_after_exit=False;n.operation_finished=False
    events=[];n.safety_event=lambda event,**kw:events.append(event)
    n.publish_status=lambda text:None;n.publish_experiment_result=lambda text:None
    n.lift_tick()
    assert n.operation_finished is finished
    assert ('whole_body_exit_stopped' in events) is finished


def test_exit_door_waits_for_imu_stop_and_new_observation():
    j=Journey(exit_door_after_stop=True)
    j.feed('STOPPED_ESTIMATED')
    j.feed('DOWN_ACCELERATING_ESTIMATED',1.)
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='WAIT_LIFT_STOP'
    assert not j.confirm() and not j.gate.can_exit(j.now,j.now)
    j.feed('DOWN_CRUISING_ESTIMATED',3.)
    j.feed('DOWN_BRAKING_ESTIMATED',1.)
    j.feed('STOPPED_ESTIMATED',.5)
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='WAIT_LIFT_STOP'
    j.feed('STOPPED_ESTIMATED',1.3)
    assert j.gate.phase=='WAIT_DESTINATION'
    assert j.confirm() and not j.gate.can_exit(j.now,j.now)
    # An OPEN packet received before completion of IMU stop hold cannot authorize exit.
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.gate.stop_confirmed_at-.01)
    assert not j.gate.can_exit(j.now,j.now)
    j.now+=.1
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.can_exit(j.now,j.now)


@pytest.mark.parametrize('state',['IMU_TIMEOUT','INVALID_IMU','CALIBRATING'])
def test_deferred_door_does_not_bypass_invalid_imu(state):
    j=Journey(exit_door_after_stop=True)
    j.feed('STOPPED_ESTIMATED');j.feed('UP_ACCELERATING_ESTIMATED',1.)
    j.feed(state)
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='FAULT' and not j.gate.can_exit(j.now,j.now)


def test_deferred_door_still_requires_manual_approval():
    j=Journey(exit_door_after_stop=True);j.arrival()
    j.now+=.1
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.exit_door_observed_after_stop
    assert not j.gate.can_exit(j.now,j.now)



def test_deferred_exit_door_does_not_reset_wait_for_imu_start():
    j=Journey(exit_door_after_stop=True)
    j.feed('STOPPED_ESTIMATED')
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='WAIT_LIFT_START'
    j.feed('DOWN_ACCELERATING_ESTIMATED',1.)
    assert j.gate.phase=='WAIT_LIFT_STOP'


@pytest.mark.parametrize('door', [('CLOSED',False,True,{}),('UNKNOWN',False,False,{})])
def test_exit_commitment_does_not_restart_lift_leg_on_door_change(door):
    j=Journey(exit_door_after_stop=True);j.arrival();j.now+=.1
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.confirm()
    class Owner(LiftCycleLink):pass
    n=Owner();n.motion_lock=threading.RLock();n.stop_active=False;n.lift_cycle=j.gate
    n.lift_startup_snapshot=lambda:dict(ready=False)
    n.lift_times=lambda:(j.now,j.now);n.operation_phase='EXITING'
    n.exit_door_check_once=True;n.last_door_state_time=j.now
    n.get_door_state=lambda:door;n.operation_finished=False
    n.request_motion_stop=lambda reason:pytest.fail(reason)
    n.lift_tick()
    assert j.gate.phase=='READY_EXIT' and j.gate.can_exit(j.now,j.now)


def test_auto_exit_needs_stop_hold_then_new_confirmed_open():
    j=Journey(exit_door_after_stop=True,auto_exit_after_stop_open=True)
    j.feed('STOPPED_ESTIMATED');j.feed('DOWN_ACCELERATING_ESTIMATED',1.)
    j.feed('DOWN_CRUISING_ESTIMATED',3.);j.feed('DOWN_BRAKING_ESTIMATED',1.)
    j.feed('STOPPED_ESTIMATED',.5)
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='WAIT_LIFT_STOP' and not j.gate.confirmed
    j.feed('STOPPED_ESTIMATED',1.3)
    assert j.gate.phase=='WAIT_DESTINATION' and not j.gate.confirmed
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.gate.stop_confirmed_at-.1)
    assert not j.gate.confirmed
    j.now+=.1
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='READY_EXIT' and j.gate.can_exit(j.now,j.now)
    assert j.gate.reason=='IMU_STOP_AND_OPEN_CONFIRMED_WAIT_EXIT'


@pytest.mark.parametrize('opened,closed',[(False,False),(False,True)])
def test_auto_exit_does_not_start_without_confirmed_open(opened,closed):
    j=Journey(exit_door_after_stop=True,auto_exit_after_stop_open=True);j.arrival();j.now+=.1
    j.gate.tick(j.now,j.now,opened=opened,closed=closed,door_observed_at=j.now)
    assert not j.gate.confirmed and not j.gate.can_exit(j.now,j.now)


@pytest.mark.parametrize('state',['IMU_TIMEOUT','INVALID_IMU','CALIBRATING'])
def test_auto_exit_cannot_bypass_invalid_imu(state):
    j=Journey(exit_door_after_stop=True,auto_exit_after_stop_open=True);j.arrival()
    j.feed(state);j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.phase=='FAULT' and not j.gate.can_exit(j.now,j.now)


def test_auto_exit_invalidated_by_new_movement():
    j=Journey(exit_door_after_stop=True,auto_exit_after_stop_open=True);j.arrival();j.now+=.1
    j.gate.tick(j.now,j.now,opened=True,door_observed_at=j.now)
    assert j.gate.can_exit(j.now,j.now)
    j.feed('UP_ACCELERATING_ESTIMATED')
    assert j.gate.phase=='FAULT' and not j.gate.can_exit(j.now,j.now)


def test_auto_exit_requires_after_stop_door_mode():
    with pytest.raises(ValueError):LiftCycle(auto_exit_after_stop_open=True)


def continuation_journey(**kwargs):
    j = Journey(exit_door_after_stop=True, allow_closed_continuation=True, **kwargs)
    j.arrival()
    return j


def resume_closed(j, state='DOWN_ACCELERATING_ESTIMATED', **changes):
    j.now += .1
    context = dict(closed=True, door_observed_at=j.now, continuation_safe=True)
    context.update(changes)
    return j.gate.receive(j.packet(state), j.now, j.now, **context)


@pytest.mark.parametrize('direction', ['UP', 'DOWN'])
def test_closed_continuation_discards_arrival_and_needs_new_complete_motion(direction):
    j = continuation_journey()
    old = dict(operation_id=j.gate.operation_id, leg_id=j.gate.leg_id,
               arrival_id=j.gate.arrival_id, confirmed=True, stamp_ros=j.now)
    deadline = j.gate.armed_at
    assert resume_closed(j, f'{direction}_ACCELERATING_ESTIMATED')
    assert j.gate.phase == 'WAIT_LIFT_STOP'
    assert j.gate.reason == 'MOTION_RESUMED_BEFORE_OPEN'
    assert j.gate.leg_id == 2 and j.gate.arrival_id == ''
    assert j.gate.stop_confirmed_at is None and j.gate.armed_at == deadline
    assert not j.gate.can_exit(j.now, j.now)
    j.feed(f'{direction}_ACCELERATING_ESTIMATED', 1.)
    j.feed(f'{direction}_CRUISING_ESTIMATED', 3.)
    j.feed(f'{direction}_BRAKING_ESTIMATED', 1.)
    j.feed('STOPPED_ESTIMATED', 1.3)
    assert j.gate.phase == 'WAIT_DESTINATION'
    old['stamp_ros'] = j.now
    assert not j.gate.confirm(old, j.now, j.now)
    assert not j.gate.can_exit(j.now, j.now)
    j.now += .1
    j.gate.tick(j.now, j.now, opened=True, door_observed_at=j.now)
    assert not j.gate.can_exit(j.now, j.now)
    assert j.confirm() and j.gate.can_exit(j.now, j.now)


@pytest.mark.parametrize('context', [
    {'closed': False}, {'closed': 1}, {'continuation_safe': False},
    {'door_observed_at': None}, {'door_observed_at': float('nan')},
    {'door_observed_at': 0.}, {'door_observed_at': 999.}])
def test_closed_continuation_requires_valid_context(context):
    j = continuation_journey()
    assert not resume_closed(j, **context)
    assert j.gate.reason == 'LIFT_MOVED_AFTER_STOP'


@pytest.mark.parametrize('age', [0., 2.])
def test_closed_continuation_rejects_pre_stop_and_stale_door(age):
    j = continuation_journey()
    observed = j.gate.stop_confirmed_at if age == 0 else j.now - age
    assert not resume_closed(j, door_observed_at=observed)
    assert j.gate.phase == 'FAULT'


@pytest.mark.parametrize('state', ['DOWN_CRUISING_ESTIMATED', 'DOWN_BRAKING_ESTIMATED'])
def test_closed_continuation_needs_new_acceleration(state):
    j = continuation_journey()
    assert not resume_closed(j, state)
    assert j.gate.phase == 'FAULT'


@pytest.mark.parametrize('previous', ['confirmed', 'opened'])
def test_closed_continuation_never_recovers_an_exit_or_open_observation(previous):
    j = continuation_journey()
    if previous == 'confirmed':
        assert j.confirm()
    else:
        j.now += .1
        j.gate.tick(j.now, j.now, opened=True, door_observed_at=j.now)
    assert not resume_closed(j)
    assert j.gate.reason == 'LIFT_MOVED_AFTER_STOP'


def test_closed_continuation_is_opt_in_and_requires_after_stop_mode():
    j = Journey(exit_door_after_stop=True)
    j.arrival()
    assert not resume_closed(j)
    assert j.gate.reason == 'LIFT_MOVED_AFTER_STOP'
    with pytest.raises(ValueError):
        LiftCycle(allow_closed_continuation=True)
    with pytest.raises(ValueError):
        LiftCycle(exit_door_after_stop=True, allow_closed_continuation=1)


def test_continuation_does_not_extend_timeout_or_accept_unqualified_stop():
    j = continuation_journey(wait_timeout=8.)
    assert resume_closed(j)
    j.feed('DOWN_ACCELERATING_ESTIMATED', 2.)
    assert j.gate.reason == 'LIFT_WAIT_TIMEOUT'
    j = continuation_journey()
    assert resume_closed(j)
    j.feed('STOPPED_ESTIMATED')
    assert j.gate.reason == 'LIFT_STOP_WITHOUT_QUALIFIED_MOTION'


@pytest.mark.parametrize('state', ['IMU_TIMEOUT', 'CALIBRATING'])
def test_continuation_cannot_bypass_imu_fault_or_operator_stop(state):
    j = continuation_journey()
    assert not resume_closed(j, state)
    assert j.gate.phase == 'FAULT'
    j.gate.fail('OPERATOR_STOP')
    assert not resume_closed(j)
    assert j.gate.reason == 'OPERATOR_STOP'


def continuation_owner(j):
    n = LiftCycleLink()
    n.motion_lock = threading.RLock()
    n.stop_active = n.shutdown_requested = n.operation_finished = n.path_checking = False
    n.lift_cycle = j.gate
    n.lift_times = lambda: (j.now, j.now)
    n.lift_imu_readiness = NS(observe=lambda *args: None)
    n.operation_phase = 'WAIT_DESTINATION'
    n.get_door_state = lambda: ('CLOSED', False, True, {})
    n.last_door_state_time = j.now
    n.navigation_unresolved = lambda: False
    n.lift_foreign_active_ids = set()
    n.arrival_map_stage = None
    n.arrival_map_ready = False
    n.inputs_valid = lambda: True
    n.doorway_region = lambda: 'INSIDE'
    n.lift_body_stopped = lambda *args: True
    n.safety_event = lambda *args, **kwargs: None
    n.publish_status = lambda *args: None
    n.lift_fault_stop = lambda: None
    return n


def test_ros_callback_forwards_closed_and_body_context_without_sending_goal():
    from std_msgs.msg import String
    j = continuation_journey()
    j.now += .1
    n = continuation_owner(j)
    events = []
    n.safety_event = lambda event, **kw: events.append(event)
    n.lift_imu_callback(String(data=json.dumps(j.packet('DOWN_ACCELERATING_ESTIMATED'))))
    assert j.gate.phase == 'WAIT_LIFT_STOP' and j.gate.leg_id == 2
    assert events == ['lift_closed_continuation']


@pytest.mark.parametrize('changes', [
    {'operation_phase': 'EXITING'}, {'operation_finished': True}, {'path_checking': True},
    {'navigation_unresolved': lambda: True}, {'lift_foreign_active_ids': {'foreign'}},
    {'arrival_map_stage': 'LOAD'}, {'arrival_map_ready': True},
    {'inputs_valid': lambda: False}, {'doorway_region': lambda: 'STRADDLING'},
    {'lift_body_stopped': lambda *args: False},
    {'get_door_state': lambda: ('UNKNOWN', False, False, {})},
    {'get_door_state': lambda: ('OPEN', True, False, {})}])
def test_ros_callback_requires_stopped_whole_body_and_no_navigation(changes):
    from std_msgs.msg import String
    j = continuation_journey()
    j.now += .1
    n = continuation_owner(j)
    for key, value in changes.items():
        setattr(n, key, value)
    n.lift_imu_callback(String(data=json.dumps(j.packet('DOWN_ACCELERATING_ESTIMATED'))))
    assert j.gate.reason == 'LIFT_MOVED_AFTER_STOP' and j.gate.phase == 'FAULT'


@pytest.mark.parametrize('flag', ['stop_active', 'shutdown_requested'])
def test_ros_callback_does_not_resume_stopped_owner(flag):
    from std_msgs.msg import String
    j = continuation_journey()
    j.now += .1
    n = continuation_owner(j)
    setattr(n, flag, True)
    n.lift_imu_callback(String(data=json.dumps(j.packet('DOWN_ACCELERATING_ESTIMATED'))))
    assert j.gate.leg_id == 1 and j.gate.phase == 'WAIT_DESTINATION'
