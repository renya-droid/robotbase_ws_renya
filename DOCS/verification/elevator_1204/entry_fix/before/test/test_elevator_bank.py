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


def test_closed_selected_door_waits_outside_instead_of_switching(monkeypatch):
    from test_motion_watchdog import Harness
    from elevator_space_navigation.elevator_bank_ros import ElevatorBankLink
    h=Harness(monkeypatch);h.bank_enabled=True;h.bank_stage='APPROACH'
    h.bank_selected=4;h.bank_selector=bank();h.bank_started=h.now;h.bank_wait_timeout=90.;h.bank_dynamic_doorway_occupied=lambda:False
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
