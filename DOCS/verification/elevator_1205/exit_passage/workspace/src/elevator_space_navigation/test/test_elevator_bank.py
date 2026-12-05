"""Arrival selection must use observations and keep a single cabin owner."""
import pytest
from elevator_space_navigation.elevator_bank import ArrivalSelector


def bank():
    return ArrivalSelector([dict(id=i,approach=[i*2.,0.,0.]) for i in range(1,6)])


@pytest.mark.parametrize('arrived',range(1,6))
def test_any_observed_arrival_can_be_selected(arrived):
    b=bank()
    for i in range(1,6):
        b.observe(i,('OPEN,confirmed_open=1' if i==arrived else 'CLOSED,confirmed_open=0')+',inputs_valid=1',10.)
    assert b.choose(0.,0.,10.1)==arrived


@pytest.mark.parametrize('text',[
    'UNKNOWN,confirmed_open=1,inputs_valid=1',
    'BLOCKED,confirmed_open=1,inputs_valid=1',
    'CLOSED,confirmed_open=1,inputs_valid=1',
    'OPEN,confirmed_open=0,inputs_valid=1',
    'OPEN,confirmed_open=1,inputs_valid=0',
    'OPEN,confirmed_open=1',
])
def test_unsafe_or_unconfirmed_arrival_is_not_selected(text):
    b=bank();b.observe(1,text,10.)
    assert b.choose(0.,0.,10.1) is None


def test_stale_or_future_observation_is_not_selected():
    b=bank();b.observe(1,'OPEN,confirmed_open=1,inputs_valid=1',10.)
    assert b.choose(0.,0.,11.) is None
    assert b.choose(0.,0.,9.) is None


def test_simultaneous_arrivals_choose_nearest_then_lock_until_shutdown():
    b=bank()
    for i in [1,4]:b.observe(i,'OPEN,confirmed_open=1,inputs_valid=1',10.)
    assert b.choose(7.,0.,10.1)==4
    b.observe(4,'CLOSED,confirmed_open=0,inputs_valid=1',10.2)
    assert not b.available(4,10.2)
    assert b.choose(2.,0.,10.3)==4  # Never divert to another cabin while moving.


def test_missing_door_observations_never_invent_an_arrival():
    assert bank().choose(0.,0.,10.) is None


def test_uncommitted_selected_cabin_cannot_approach_or_switch(monkeypatch):
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    h=Harness(monkeypatch);h.bank_enabled=True;h.bank_stage='APPROACH'
    h.bank_selected=4;h.bank_selector=bank();h.bank_started=h.now;h.bank_wait_timeout=90.;h.bank_dynamic_doorway_occupied=lambda:False
    h.bank_approach_authorized=lambda *args:False  # No opening was committed for this cabin.
    h.bank_selector.observe(4,'CLOSED,confirmed_open=0,inputs_valid=1',h.now)
    h.bank_selector.observe(1,'OPEN,confirmed_open=1,inputs_valid=1',h.now)
    ElevatorBankLink.bank_tick(h)
    assert not h.stop_active and h.operation_phase=='BANK_WAIT_OPEN'
    assert not h.nav_client.sent and h.bank_selected==4


def test_old_endpoint_success_does_not_allow_boarding(monkeypatch):
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    h=Harness(monkeypatch);h.bank_stage='APPROACH';h.bank_selected=3
    ElevatorBankLink.bank_approach_result(h,0.,-4.)
    assert h.bank_stage=='APPROACH' and h.operation_phase=='BANK_APPROACH'
    assert not h.stop_active


def test_approach_requires_entire_body_outside(monkeypatch):
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    h=Harness(monkeypatch);h.bank_stage='APPROACH';h.bank_selected=3
    h.robot_y=0.
    ElevatorBankLink.bank_approach_result(h,0.,0.)
    assert h.stop_active and h.stop_reason=='BANK_APPROACH_NOT_OUTSIDE'


def test_arrived_open_door_does_not_require_another_close_open_cycle(monkeypatch):
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    h=Harness(monkeypatch);h.bank_stage='APPROACH';h.bank_selected=3
    ElevatorBankLink.bank_approach_result(h,0.,-1.)
    assert h.bank_stage=='READY_TO_BOARD' and h.waypoint_cycle_closed_seen


@pytest.mark.parametrize('condition,expected',[
    ('uncertain_outside',None),
    ('straddling','BANK_APPROACH_LEFT_OUTSIDE'),
    ('closed',None),
    ('stale','BANK_DOOR_OBSERVATION_LOST'),
    ('ordinary_mode','DOOR_NOT_CONFIRMED_OPEN'),
])
def test_approach_can_observe_again_outside_but_never_cross_unconfirmed(monkeypatch,condition,expected):
    from test_motion_watchdog import Harness
    from std_msgs.msg import String
    h=Harness(monkeypatch);h.bank_enabled=True;h.operation_phase='BANK_APPROACH';h.goal_sent=True
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,confirmed_closed=0,inputs_valid=1'))
    if condition=='straddling':h.robot_y=0.
    if condition=='closed':h.door_state_callback(String(data='CLOSED,confirmed_closed=1,inputs_valid=1'))
    if condition=='stale':h.last_door_state_time=h.now-2.
    if condition=='ordinary_mode':h.bank_enabled=False
    h.watchdog_tick()
    assert h.stop_reason==expected


def test_approach_does_not_auto_board_even_when_door_is_open(monkeypatch):
    from test_waypoint_cycle import ready
    h=ready(monkeypatch);h.bank_enabled=True;h.bank_stage='APPROACH'
    h.waypoint_cycle_armed=True;h.waypoint_cycle_closed_seen=True
    h.fresh();h.maybe_start_on_closed_door()
    assert not h.entry_enabled


def test_at_approach_point_uncertain_door_still_forbids_boarding(monkeypatch):
    from test_waypoint_cycle import ready
    from std_msgs.msg import String
    h=ready(monkeypatch);h.bank_enabled=True;h.bank_stage='READY_TO_BOARD'
    h.waypoint_cycle_armed=True;h.waypoint_cycle_closed_seen=True
    h.door_state_callback(String(data='UNKNOWN,confirmed_open=0,inputs_valid=1'))
    h.maybe_start_on_closed_door()
    assert not h.entry_enabled



def test_degenerate_geometry_is_rejected_before_any_subscription(tmp_path):
    from types import SimpleNamespace
    import yaml
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    path=tmp_path/'bank.yaml'
    path.write_text(yaml.safe_dump({'elevators':[dict(id=1,door_topic='/door',approach=[0.,-2.,0.],parameters=dict(door_left_x=0.,door_left_y=0.,door_right_x=0.,door_right_y=0.))]}))
    subscriptions=[]
    h=SimpleNamespace(declare_parameter=lambda *args:None,
        get_parameter=lambda name:SimpleNamespace(value=str(path)),
        stop_latching_enabled=True,auto_start_on_closed=False,use_full_door_cycle=True,
        use_door_open_check=True,switch_map_after_exit=False,
        create_subscription=lambda *args,**kwargs:subscriptions.append(args))
    with pytest.raises(ValueError,match='endpoints must be distinct'):
        ElevatorBankLink.setup_elevator_bank(h)
    assert not subscriptions


@pytest.mark.parametrize('selected', [1, 2])
def test_selected_cabin_uses_its_front_bounds_or_legacy_shared_defaults(monkeypatch, selected):
    from std_msgs.msg import String
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank import DOOR_FRONT_KEYS
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
    h = Harness(monkeypatch)
    h.bank_enabled, h.bank_stage, h.bank_selected = True, 'WAIT_ARRIVAL', None
    h.bank_started, h.bank_wait_timeout = h.now, 90.
    defaults = dict(zip(DOOR_FRONT_KEYS, [-.4, .4, 0., .6]))
    bounds = dict(zip(DOOR_FRONT_KEYS, [-.2, .3, .1, .8]))
    h.bank_door_front_defaults = dict(defaults, use_door_front_forbidden=True)
    # Simulate an unrelated cabin's previous values; missing overrides must reset.
    for key in DOOR_FRONT_KEYS:
        setattr(h, key, 9.)
    base = dict(door_left_x=-.5, door_left_y=0., door_right_x=.5, door_right_y=0.,
                elevator_inside_sign=1.)
    h.bank_selector = ArrivalSelector([
        dict(id=1, approach=[0.,-1.,0.], parameters=dict(base, **bounds)),
        dict(id=2, approach=[0.,-1.,0.], parameters=base),
    ])
    message = String(data='OPEN,confirmed_open=1,inputs_valid=1')
    h.bank_messages = {selected: message}
    h.bank_selector.observe(selected, message.data, h.now)
    h.configure_door_based_frame = lambda: ElevatorEntryMapDiff.configure_door_based_frame(h)
    h.use_door_based_elevator, h.grid_step = True, .1
    class GeometryPublished(Exception):
        pass
    def published():
        raise GeometryPublished()
    h.publish_geometry_markers = published
    with pytest.raises(GeometryPublished):
        ElevatorBankLink.bank_tick(h)
    assert h.bank_selected == selected
    assert {key: getattr(h, key) for key in DOOR_FRONT_KEYS} == (bounds if selected == 1 else defaults)
    assert ElevatorEntryMapDiff.is_in_door_front_area(h, .1, .3)
    assert not ElevatorEntryMapDiff.is_in_door_front_area(h, 2., 2.)


@pytest.mark.parametrize('bounds', [
    {'door_front_local_x_min': -.3},
    dict(door_front_local_x_min=1., door_front_local_x_max=0.,
         door_front_local_y_min=0., door_front_local_y_max=1.),
    dict(door_front_local_x_min=-.3, door_front_local_x_max=.3,
         door_front_local_y_min=0., door_front_local_y_max=float('nan')),
    {'use_door_front_forbidden': 1},
])
def test_invalid_front_overrides_are_rejected_before_any_subscription(tmp_path, bounds):
    from types import SimpleNamespace
    import yaml
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    path = tmp_path/'bank.yaml'
    params = dict(door_left_x=-.5, door_left_y=0., door_right_x=.5, door_right_y=0., **bounds)
    path.write_text(yaml.safe_dump({'elevators': [dict(id=1, door_topic='/door',
        approach=[0.,-2.,0.], parameters=params)]}))
    subscriptions = []
    h = SimpleNamespace(get_parameter=lambda name: SimpleNamespace(value=str(path)),
        stop_latching_enabled=True, auto_start_on_closed=False, use_full_door_cycle=True,
        use_door_open_check=True, switch_map_after_exit=False,
        create_subscription=lambda *args, **kwargs: subscriptions.append(args))
    with pytest.raises(ValueError, match='Door-front|use_door_front'):
        ElevatorBankLink.setup_elevator_bank(h)
    assert not subscriptions


@pytest.fixture
def waiting_bank(monkeypatch):
    from std_msgs.msg import String
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
    h = Harness(monkeypatch)
    h.bank_enabled, h.bank_stage, h.bank_selected = True, 'WAIT_ARRIVAL', None
    h.bank_started, h.bank_wait_timeout = h.now, 90.
    h.bank_messages = {}
    h.entry_enabled = False
    params = dict(door_left_x=-.5, door_left_y=0., door_right_x=.5,
                  door_right_y=0., elevator_inside_sign=1.)
    h.bank_selector = ArrivalSelector([
        dict(id=2, approach=[0., -1., 0.], parameters=params),
        dict(id=3, approach=[2., -1., 0.], parameters=params),
    ])
    h.bank_tick = lambda **kwargs: ElevatorBankLink.bank_tick(h, **kwargs)
    h.bank_approach_authorized = ElevatorBankLink.bank_approach_authorized.__get__(h)
    h.bank_point_blocks_approach = ElevatorBankLink.bank_point_blocks_approach.__get__(h)
    h.observe_door = lambda index, text: ElevatorBankLink.bank_door_callback(
        h, index, String(data=text))
    h.configure_door_based_frame = lambda: ElevatorEntryMapDiff.configure_door_based_frame(h)
    h.publish_geometry_markers = lambda: None
    h.bank_dynamic_doorway_occupied = lambda: False
    return h


def test_short_confirmed_open_binds_cabin_without_dispatching_navigation(waiting_bank):
    h = waiting_bank
    h.observe_door(3, 'OPEN,confirmed_open=1,inputs_valid=1')
    assert h.bank_selected == 3 and h.bank_stage == 'APPROACH'
    assert not h.nav_client.sent and not h.entry_enabled
    assert any(e['event'] == 'bank_arrival_selected' and e['selected_id'] == 3
               and e['source'] == 'door_callback' for e in h.events())


@pytest.mark.parametrize('changed', ['CLOSED', 'BLOCKED', 'UNKNOWN'])
def test_confirmed_arrival_allows_only_outside_approach_after_door_changes(waiting_bank, changed):
    h = waiting_bank
    h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    h.now += .1
    h.observe_door(2, f'{changed},confirmed_open=0,inputs_valid=1')
    h.now += .4
    h.bank_tick()
    assert h.bank_selected == 2 and h.operation_phase == 'BANK_APPROACH'
    assert len(h.nav_client.sent) == 1
    assert not h.entry_enabled
    h.nav_pending = h.goal_sent = False
    h.nav_terminal = True
    assert not h.submit_navigation(0., 1., mode='entry')


def test_stale_door_source_cannot_start_approach_after_callback_selection(waiting_bank):
    h = waiting_bank
    h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    h.now += 1.1  # The selected detector is now stale; the old opening cannot hide it.
    h.bank_tick()
    assert h.bank_selected == 2 and not h.nav_client.sent


@pytest.mark.parametrize('changed', ['wrong_goal', 'inside_goal', 'straddling', 'no_open', 'stale', 'wrong_stage'])
def test_committed_open_cannot_authorize_other_targets_or_unsafe_body(waiting_bank, changed):
    h = waiting_bank
    h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    x, y = 0., -1.
    if changed == 'wrong_goal':
        x = .5
    elif changed == 'inside_goal':
        y = 1.
    elif changed == 'straddling':
        h.robot_y = -.2
    elif changed == 'no_open':
        h.bank_approach_open_confirmed = False
    elif changed == 'stale':
        h.last_door_state_time = h.now-2.
    else:
        h.bank_stage = 'READY_TO_BOARD'
    assert not h.submit_navigation(x, y, mode='bank_approach')
    assert not h.nav_client.sent


def test_approach_completion_discards_opening_and_requires_fresh_open_for_entry(waiting_bank):
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    h = waiting_bank
    h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    h.observe_door(2, 'CLOSED,confirmed_open=0,inputs_valid=1')
    ElevatorBankLink.bank_approach_result(h, 0., -1.)
    assert h.bank_stage == 'READY_TO_BOARD' and not h.bank_approach_open_confirmed
    assert not h.submit_navigation(0., 1., mode='entry')
    assert not h.nav_client.sent


@pytest.mark.parametrize('text', [
    'OPEN,confirmed_open=0,inputs_valid=1',
    'OPEN,confirmed_open=1,inputs_valid=0',
    'CLOSED,confirmed_open=1,inputs_valid=1',
    'BLOCKED,confirmed_open=1,inputs_valid=1',
])
def test_callback_never_selects_unconfirmed_or_invalid_open(waiting_bank, text):
    h = waiting_bank
    h.observe_door(2, text)
    assert h.bank_selected is None and not h.nav_client.sent


@pytest.mark.parametrize('condition', ['stopped', 'shutdown', 'invalid_inputs', 'navigation_active'])
def test_callback_selection_respects_existing_owner_gates(waiting_bank, condition):
    h = waiting_bank
    if condition == 'stopped':
        h.stop_active = True
    elif condition == 'shutdown':
        h.shutdown_requested = True
    elif condition == 'invalid_inputs':
        h.inputs_valid = lambda: False
    else:
        h.nav_pending = True
    h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    assert h.bank_selected is None and not h.nav_client.sent


def test_open_before_waypoint_arrival_cannot_select_cabin(waiting_bank):
    h = waiting_bank
    h.bank_stage = 'WAIT_WAYPOINT'
    h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    h.observe_door(2, 'CLOSED,confirmed_open=0,inputs_valid=1')
    h.bank_stage = 'WAIT_ARRIVAL'
    h.bank_tick()
    assert h.bank_selected is None and not h.nav_client.sent


@pytest.mark.parametrize('stage', ['WAIT_ARRIVAL', 'READY_TO_BOARD', 'APPROACH'])
def test_zero_wait_timeout_does_not_stop_after_thirty_minutes(waiting_bank, stage):
    h = waiting_bank
    h.bank_wait_timeout = 0.
    if stage != 'WAIT_ARRIVAL':
        h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
    h.bank_stage = stage
    h.bank_ready_at = h.now
    h.now += 1800.
    h.bank_tick()
    assert not h.stop_active and not h.nav_client.sent
    if stage == 'WAIT_ARRIVAL':
        h.fresh()
        h.observe_door(2, 'OPEN,confirmed_open=1,inputs_valid=1')
        h.bank_tick()
        assert h.bank_selected == 2 and len(h.nav_client.sent) == 1


def test_positive_reopening_timeout_remains_available(waiting_bank):
    h = waiting_bank
    h.bank_stage = 'READY_TO_BOARD'
    h.bank_ready_at = h.now
    h.now += 91.
    h.bank_tick()
    assert h.stop_active and h.stop_reason == 'BANK_OPEN_RECONFIRM_TIMEOUT'
