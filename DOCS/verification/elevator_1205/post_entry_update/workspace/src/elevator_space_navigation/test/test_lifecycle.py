from types import SimpleNamespace as NS

import pytest
from action_msgs.msg import GoalStatus, GoalStatusArray
from std_msgs.msg import String

from elevator_space_navigation.lift_readiness import ImuReadiness
from elevator_space_navigation.lift_cycle import LiftCycle
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.elevator_entry_map_diff import restore_costmap_profile_on_shutdown
from test_motion_watchdog import Harness


def packet(t, seq=1, **changes):
    p=dict(schema=1,monitor_id='m',generation=1,frame_id='imu',sequence=seq,
           sample_sequence=seq,sample_stamp_ros=t,sample_age_seconds=0.,
           calibrated=True,state='STOPPED_ESTIMATED')
    p.update(changes)
    return p


@pytest.mark.parametrize('changes',[{'sample_stamp_ros':99.}, {'sample_stamp_ros':0.},
    {'sample_stamp_ros':102.}, {'sample_age_seconds':2.}, {'state':'UNKNOWN'},
    {'state':'CALIBRATING'}, {'state':'UP_CRUISING_ESTIMATED'}, {'calibrated':False},
    {'sequence':True}, {'sample_sequence':0}])
def test_startup_requires_current_boot_stopped_imu(changes):
    r=ImuReadiness(99.5,1.5);r.observe(packet(100.,**changes),100.,100.)
    assert not r.ready(100.,100.)


def test_repeated_imu_does_not_extend_startup_readiness_and_restart_recalibrates():
    r=ImuReadiness(99.,1.5);p=packet(100.)
    r.observe(p,100.,100.);assert r.ready(100.,100.)
    r.observe(p,101.,101.);assert not r.ready(101.6,101.6)
    r.observe(packet(102.,monitor_id='restart',calibrated=False),102.,102.)
    assert not r.ready(102.,102.)


class Owner(LiftCycleLink,Harness):
    def __init__(self,monkeypatch):
        super().__init__(monkeypatch)
        self.lift_cycle_enabled=True
        self.lift_cycle=LiftCycle()
        self.lift_startup_since=None
        self.lift_startup_settle_sec=1.
        self.lift_imu_readiness=ImuReadiness(99.,1.5)
        self.lift_imu_readiness.observe(packet(100.),100.,100.)
        self.lift_foreign_active_ids=set();self.lift_nav_status_seen=False
        self.lift_body_stopped=lambda *args:True

    def ready(self):
        self.lift_startup_snapshot()
        self.now+=1.1;self.fresh()
        self.lift_imu_readiness.observe(packet(self.now,2),self.now,self.now)
        return self.lift_start_ready()


def test_readiness_waits_for_all_dependencies_and_does_not_automatically_unlock(monkeypatch):
    n=Owner(monkeypatch);n.stop_active=True
    assert not n.lift_start_ready()
    assert n.ready() and n.stop_active
    n.nav_client.server_is_ready=lambda:False
    assert not n.lift_start_ready() and not n.reset_safety_stop()
    assert n.stop_active


def test_pending_start_is_not_queued_for_communication_recovery(monkeypatch):
    n=Owner(monkeypatch);n.entry_enabled=False
    n.entry_start_callback(NS(data=True))
    assert not n.entry_enabled and not n.nav_client.sent
    assert n.ready()
    assert not n.entry_enabled and not n.nav_client.sent


def test_manual_start_during_stability_wait_does_not_release_motion(monkeypatch):
    n=Owner(monkeypatch);n.entry_enabled=False
    n.lift_start_ready=lambda:False
    n.lift_startup_snapshot=lambda:dict(
        ready=False,checks={'door_open':True,'body_stopped':True},stable=False)
    n.entry_start_callback(NS(data=True))
    assert not n.entry_enabled and not n.nav_client.sent
    assert not n.safety_lock_pub.messages
    assert n.statuses[-1]=='開始待ち：起動条件の1秒安定確認中です'


def test_foreign_active_nav_goal_blocks_restart_and_is_never_adopted(monkeypatch):
    n=Owner(monkeypatch);n.stop_active=True;assert n.ready()
    msg=GoalStatusArray();s=GoalStatus();s.goal_info.goal_id.uuid=[7]*16
    s.status=GoalStatus.STATUS_EXECUTING;msg.status_list=[s]
    n.lift_nav_status_callback(msg)
    assert not n.reset_safety_stop() and n.nav_goal_uuid is None
    s.status=GoalStatus.STATUS_SUCCEEDED;n.lift_nav_status_callback(msg)
    assert not n.lift_start_ready() # Must settle again, not immediately unlock.
    assert n.stop_active


def test_shutdown_blocks_operator_release_and_new_goals(monkeypatch):
    n=Harness(monkeypatch);n.shutdown_requested=True
    assert not n.reset_safety_stop()
    assert not n.submit_navigation(0.,1.,'entry')
    n.entry_enabled=False;n.entry_start_callback(NS(data=True))
    assert not n.entry_enabled and not n.nav_client.sent


@pytest.mark.parametrize('finished', [False, True])
def test_shutdown_of_passive_node_keeps_keyop_unlocked(monkeypatch, finished):
    n = Harness(monkeypatch)
    n.timer = NS(cancel=lambda: None)
    n.dynamic_costmap_profile = False
    n.operation_phase = 'FINISHED' if finished else 'WAIT_START'
    n.operation_finished = finished
    # A completed run retains enabled=True in the published entry state.
    n.entry_enabled = finished
    monkeypatch.setattr('elevator_space_navigation.elevator_entry_map_diff.rclpy.ok', lambda: True)

    result = restore_costmap_profile_on_shutdown(n, NS(spin_once=lambda **kw: None))

    assert result['nav_unresolved'] is False
    assert n.shutdown_requested and not n.stop_active
    assert not n.safety_lock_pub.messages and not n.cmd_vel_pub.messages
    assert n.events()[-2]['event'] == 'shutdown_requested'
    assert n.events()[-2]['passive'] is True
    assert n.events()[-1]['event'] == 'shutdown_complete'


def test_shutdown_waits_for_terminal_not_just_cancel_acceptance(monkeypatch):
    n=Harness(monkeypatch);goal=n.accepted_goal();n.timer=NS(cancel=lambda:None)
    n.dynamic_costmap_profile=False
    monkeypatch.setattr('elevator_space_navigation.elevator_entry_map_diff.rclpy.ok',lambda:True)
    def spin(**kwargs):
        n.now+=.1;n.watchdog_tick()
        if not goal.cancel.done():
            goal.cancel.set_result(NS(return_code=0,goals_canceling=[NS(goal_id=goal.goal_id)]))
        if n.now>100.4 and not goal.result.done():
            goal.result.set_result(NS(status=GoalStatus.STATUS_CANCELED))
    result=restore_costmap_profile_on_shutdown(n,NS(spin_once=spin),timeout_sec=1.)
    assert n.now>100.4 and not result['nav_unresolved'] and n.shutdown_requested
    assert result['physical_stop_verified'] is False and result['odom_stop_observed'] is None
    assert n.stop_active and goal.cancel_calls==1


def test_shutdown_timeout_and_late_terminal_never_resume(monkeypatch):
    n=Harness(monkeypatch);g=n.accepted_goal();n.timer=NS(cancel=lambda:None)
    n.dynamic_costmap_profile=False
    monkeypatch.setattr('elevator_space_navigation.elevator_entry_map_diff.rclpy.ok',lambda:True)
    def spin(**kwargs):n.now+=.1;n.watchdog_tick()
    result=restore_costmap_profile_on_shutdown(n,NS(spin_once=spin),timeout_sec=.3)
    assert result['nav_unresolved'] and n.events()[-1]['event']=='shutdown_unconfirmed'
    g.result.set_result(NS(status=GoalStatus.STATUS_SUCCEEDED))
    assert n.stop_active and n.operation_phase=='STOP_LATCHED' and n.shutdown_requested


def test_imu_return_only_updates_passive_readiness_not_ride_permission(monkeypatch):
    import json
    n=Owner(monkeypatch);n.stop_active=True
    n.lift_cycle.arm(n.now,n.now);n.lift_cycle.fail('LIFT_IMU_STALE')
    n.now+=.1
    n.lift_imu_callback(String(data=json.dumps(packet(n.now,2))))
    n.lift_tick()
    assert n.stop_active and n.lift_cycle.reason=='LIFT_IMU_STALE'
    assert not n.lift_cycle.confirmed


def test_restart_creates_new_owner_and_no_adopted_goal_or_trip(monkeypatch):
    a=Owner(monkeypatch);b=Owner(monkeypatch)
    assert a.sweep_owner_id!=b.sweep_owner_id
    assert b.nav_goal_uuid is None and b.lift_cycle.operation_id==''
    assert not b.lift_cycle.confirmed and b.lift_cycle.phase=='IDLE'


def test_installed_executor_compatibility_joins_workers_before_entity_destruction():
    from concurrent.futures import ThreadPoolExecutor
    from elevator_space_navigation.executor_cleanup import shutdown_executor
    events=[];pool=ThreadPoolExecutor(2)
    for _ in range(20):pool.submit(lambda:events.append('worker'))
    def stop():
        assert events.count('worker')==20
        events.append('executor_stop')
    executor=NS(shutdown=stop,_executor=pool)
    shutdown_executor(executor)
    events.append('destroy_node')
    assert events.count('worker')==20 and events[-1]=='destroy_node'
    with pytest.raises(RuntimeError):pool.submit(lambda:None)


def test_newer_executor_uses_public_join_argument():
    from elevator_space_navigation.executor_cleanup import shutdown_executor
    calls=[]
    def shutdown(wait_for_threads=False):calls.append(wait_for_threads)
    shutdown_executor(NS(shutdown=shutdown))
    assert calls==[True]


def test_suspended_ros_callback_is_closed_while_guard_is_still_alive():
    from rclpy.task import Task,Future
    from elevator_space_navigation.executor_cleanup import shutdown_executor
    events=[]
    class Executor:
        def __init__(self):self._pending_tasks={};self._ready_tasks=[]
        def _call_task_in_next_spin(self,task):self._ready_tasks.append(task)
        def shutdown(self):events.append('guard_destroy')
    executor=Executor();waiting=Future(executor=executor)
    async def handler():
        try:await waiting
        finally:
            assert 'guard_destroy' not in events
            events.append('callback_closed')
    task=Task(handler,executor=executor);executor._pending_tasks[task]=None
    task();assert not task.done()
    shutdown_executor(executor)
    assert events==['callback_closed','guard_destroy'] and task.cancelled()


@pytest.mark.parametrize('observer', ['door_evaluator','imu'])
def test_observer_signal_defers_context_destruction_until_spin_returns(monkeypatch,observer):
    import signal
    from elevator_space_navigation import observer_lifecycle
    from elevator_imu_monitor import node as imu_node
    module=observer_lifecycle if observer=='door_evaluator' else imu_node
    events=[];handlers={}
    monkeypatch.setattr(module.rclpy,'init',lambda **kw:events.append('init_no_auto_shutdown'))
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'shutdown',lambda:events.append('context_destroy'))
    def install(sig,handler):handlers[sig]=handler;return None
    monkeypatch.setattr(module.signal,'signal',install)
    node=NS(destroy_node=lambda:events.append('node_destroy'))
    def spin(**kw):
        events.append('callback');handlers[signal.SIGTERM](signal.SIGTERM,None)
        assert 'context_destroy' not in events
    executor=NS(add_node=lambda n:None,spin_once=spin,shutdown=lambda:events.append('executor_stop'))
    monkeypatch.setattr(module,'SingleThreadedExecutor',lambda:executor)
    if observer=='imu':
        monkeypatch.setattr(module,'ElevatorImuMonitor',lambda:node);module.main()
    else:module.run_observer(lambda:node)
    assert events[-3:]==['executor_stop','node_destroy','context_destroy']


@pytest.mark.parametrize('lost', ['imu', 'inputs', 'evaluation'])
def test_accepted_preboard_request_latches_data_loss_until_operator_action(monkeypatch, lost):
    n=Owner(monkeypatch)
    assert n.ready()
    n.entry_enabled=True;n.operation_finished=False;n.operation_phase='WAIT_INITIAL_OPEN'
    if lost=='imu':
        n.lift_imu_readiness.ready=lambda *args:False
    elif lost=='inputs':
        n.inputs_valid=lambda:False
    else:
        n.sweep_monitor_enabled=True
        n.sweep_gate=NS(ready=True,received=n.now-10.,timeout=1.5)
        n.sweep_snapshot=lambda:{}
    n.lift_tick()
    assert n.stop_active and n.stop_reason=='LIFT_PREBOARD_DATA_UNAVAILABLE'
    n.lift_imu_readiness.ready=lambda *args:True;n.inputs_valid=lambda:True
    n.sweep_monitor_enabled=False
    n.lift_tick()
    assert n.stop_active and not n.entry_enabled and not n.nav_client.sent


@pytest.mark.parametrize('lost', ['imu', 'inputs', 'evaluation'])
def test_enabled_preboard_data_wait_keeps_request_and_rechecks_before_release(monkeypatch, lost):
    n = Owner(monkeypatch); assert n.ready()
    n.preboard_data_wait_enabled = True
    n.entry_enabled = True; n.operation_finished = False; n.operation_phase = 'WAIT_INITIAL_OPEN'
    n.path_checking = True; n.lift_pending_entry = (0., 1., n.now+10.)
    old_epoch = n.motion_epoch
    if lost == 'imu': n.lift_imu_readiness.ready = lambda *a: False
    elif lost == 'inputs': n.inputs_valid = lambda: False
    else:
        n.sweep_monitor_enabled = True; n.sweep_gate = NS(ready=True, received=n.now-10., timeout=1.5)
        n.sweep_snapshot = lambda: {}
    n.lift_tick()
    assert n.preboard_data_waiting and n.entry_enabled and not n.operation_finished and not n.stop_active
    assert n.motion_epoch > old_epoch and not n.path_checking and n.lift_pending_entry is None
    assert n.safety_lock_pub.messages[-1].data is True
    assert not n.submit_navigation(0., 1., 'entry') and not n.nav_client.sent
    n.now += 600.; n.fresh(); n.lift_tick()
    assert n.preboard_data_waiting and n.entry_enabled and not n.operation_finished
    n.lift_imu_readiness.ready = lambda *a: True; n.inputs_valid = lambda: True
    n.sweep_monitor_enabled = False; n.lift_startup_since = None
    n.fresh()
    n.lift_tick()
    assert n.preboard_data_waiting  # Fresh start conditions must settle first.
    n.now += 1.1; n.fresh(); n.lift_tick()
    assert not n.preboard_data_waiting and not n.stop_active and n.entry_enabled
    assert n.safety_lock_pub.messages[-1].data is False and not n.nav_client.sent


def test_manual_stop_during_data_wait_is_never_automatically_released(monkeypatch):
    n = Owner(monkeypatch); assert n.ready(); n.preboard_data_wait_enabled = True
    n.lift_imu_readiness.ready = lambda *a: False
    n.lift_tick(); assert n.preboard_data_waiting
    n.request_motion_stop('MANUAL_STOP')
    n.now += 10.; n.fresh(); n.lift_imu_readiness.ready = lambda *a: True
    n.lift_tick()
    assert n.stop_active and n.stop_reason == 'MANUAL_STOP' and not n.entry_enabled
    assert n.safety_lock_pub.messages[-1].data is True


def test_data_wait_does_not_relax_boarding_motion_or_inside_gate(monkeypatch):
    n = Owner(monkeypatch); assert n.ready(); n.preboard_data_wait_enabled = True
    n.operation_phase = 'ENTERING'; n.lift_imu_readiness.ready = lambda *a: False
    n.lift_tick()
    assert n.stop_active and n.stop_reason == 'LIFT_IMU_UNAVAILABLE_DURING_BOARDING'


def test_data_wait_inside_doorway_becomes_a_stop(monkeypatch):
    n = Owner(monkeypatch); assert n.ready(); n.preboard_data_wait_enabled = True
    n.lift_imu_readiness.ready = lambda *a: False; n.robot_y = 0.
    n.lift_tick()
    assert n.stop_active and n.stop_reason == 'PREBOARD_WAIT_BODY_NOT_OUTSIDE'


def test_preboard_data_recovery_without_odometry_stop_keeps_lock(monkeypatch):
    n = Owner(monkeypatch); assert n.ready(); n.preboard_data_wait_enabled = True
    n.lift_imu_readiness.ready = lambda *a: False; n.lift_tick()
    n.lift_imu_readiness.ready = lambda *a: True
    n.lift_body_stopped = lambda *a: False
    for _ in range(3):
        n.now += 1.; n.fresh(); n.lift_tick()
    assert n.preboard_data_waiting and not n.stop_active and n.entry_enabled
    assert n.safety_lock_pub.messages[-1].data is True and not n.nav_client.sent


def test_passive_body_samples_update_during_motion_lock_and_still_expire(monkeypatch):
    import threading
    from nav_msgs.msg import Odometry
    n=Owner(monkeypatch)
    n.lift_body_lock=threading.RLock()
    n.lift_body_received=n.lift_body_stamp=n.lift_body_quiet_at=None
    n.lift_body_stop_hold_sec=.5
    packet=Odometry();packet.header.stamp.sec=int(n.now)
    packet.header.stamp.nanosec=int((n.now-int(n.now))*1e9)
    done=threading.Event()
    with n.motion_lock:
        t=threading.Thread(target=lambda:(n.lift_odom_callback(packet),done.set()))
        t.start()
        assert done.wait(.5), 'passive odom must not queue behind planning/motion lock'
    t.join()
    assert n.lift_body_received==n.now
    n.now+=.6
    assert not LiftCycleLink.lift_body_stopped(n,n.now,n.now)
