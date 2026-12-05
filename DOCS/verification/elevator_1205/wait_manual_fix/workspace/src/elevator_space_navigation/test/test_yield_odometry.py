"""Multi-rate AMCL/scan alignment through actual stamped odometry messages."""
import math
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest
from nav_msgs.msg import Odometry

from elevator_space_navigation.yield_odometry import YieldOdometry
from elevator_space_navigation.exiting_yield import DoorApproach
from elevator_space_navigation.exiting_yield_ros import ExitingYieldLink
from elevator_space_navigation.input_health import InputHealth
from sensor_msgs.msg import LaserScan


def odom(t, x=0., y=0., yaw=0., speed=0., frame='odom', child='body'):
    m = Odometry(); ns = round(t*1e9)
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 10**9)
    m.header.frame_id, m.child_frame_id = frame, child
    m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw*.5), math.cos(yaw*.5)
    m.twist.twist.linear.x = float(speed)
    return m


def history(moving=False):
    h = YieldOdometry()
    for i in range(61):
        t = 100.+i*.02
        h.observe(odom(t, x=(t-100.)*.08 if moving else 0., speed=.08 if moving else 0.), t)
    return h


def test_old_but_valid_amcl_pose_is_aligned_to_new_moving_scan():
    h = history(moving=True)
    pose, frame = h.project((10., 20., math.pi/2), 100., 101.2, 101.2, 101.2)
    assert frame == 'body'
    assert pose == pytest.approx((10., 20.096, math.pi/2))
    # A stationary world return remains stationary after body travel is added.
    assert pose[1]+(.904) == pytest.approx(21.)


def test_stationary_one_hz_amcl_does_not_reset_a_diagonal_approach_hold():
    h = YieldOdometry(); detector = DoorApproach()
    results = []
    for i in range(61):
        t = 100.+i*.02
        h.observe(odom(t), t)
        if i % 5:
            continue
        # AMCL's last acquisition is up to 0.9 s old. Wheel odometry keeps
        # every new scan time covered without changing AMCL's deadline.
        pose_stamp = 100.+int(t-100.)
        pose, _ = h.project((0., -1., 0.), pose_stamp, t, t, t)
        elapsed = t-100.
        points = np.array([(.45-.22*elapsed+dx, .9-.3*elapsed)
                           for dx in np.linspace(-.08, .08, 7)])
        results.append(detector.observe(points, t, pose))
    assert any(r is not None and r['observed_sec'] >= .5 for r in results)


def test_yaw_interpolation_crosses_pi_without_a_full_turn():
    h = YieldOdometry()
    h.observe(odom(100., yaw=math.radians(179)), 100.)
    h.observe(odom(100.1, yaw=math.radians(-179)), 100.1)
    pose, _ = h.project((0., 0., math.pi/4), 100., 100.05, 100.1, 100.1)
    assert pose[2] == pytest.approx(math.radians(46))


@pytest.mark.parametrize('fault', ['receipt_stale', 'stamp_stale', 'missing_baseline', 'scan_future',
                                 'old_map_pose', 'gap', 'frame_change', 'jump', 'speed'])
def test_missing_stale_or_discontinuous_odometry_cannot_supply_a_pose(fault):
    h = history()
    args = [(0., 0., 0.), 100., 101.2, 101.2, 101.2]
    if fault == 'receipt_stale': args[3] += .3
    if fault == 'stamp_stale': args[4] += .3
    if fault == 'missing_baseline': args[1] = 99.
    if fault == 'scan_future': args[2] += .1
    if fault == 'old_map_pose': args[2] += 2.
    if fault == 'gap':
        h.observe(odom(101.5), 101.5); args[2:] = [101.5, 101.5, 101.5]
    if fault == 'frame_change':
        h.observe(odom(101.22, frame='other'), 101.22); args[2:] = [101.22]*3
    if fault == 'jump':
        h.observe(odom(101.22, x=1.), 101.22); args[2:] = [101.22]*3
    if fault == 'speed':
        h.observe(odom(101.22, speed=.4), 101.22); args[2:] = [101.22]*3
    with pytest.raises(ValueError): h.project(*args)


def test_duplicate_odometry_does_not_refresh_its_deadline():
    h = history()
    h.observe(odom(101.2), 101.5)
    with pytest.raises(ValueError, match='STALE'):
        h.project((0., 0., 0.), 100., 101.2, 101.5, 101.5)


@pytest.mark.parametrize('fault', ['quaternion', 'nonfinite', 'empty_frame'])
def test_invalid_odometry_clears_the_pose_history(fault):
    h = history(); m = odom(101.22)
    if fault == 'quaternion': m.pose.pose.orientation.w = 0.
    if fault == 'nonfinite': m.pose.pose.position.x = float('nan')
    if fault == 'empty_frame': m.child_frame_id = ''
    h.observe(m, 101.22)
    assert not h.samples


def scene_model():
    # Run the production scan/pose gate with real message stamps and health
    # tracking, without constructing a Node, TF listener or action client.
    n = ExitingYieldLink()
    n.robot_x, n.robot_y, n.robot_yaw = 10., 20., math.pi/2
    n.motion_base_frame = 'body'
    n.hokuyo_scan_topic = ''
    n.exiting_yield_scan_max_age_sec = .3
    n.lift_body_lock = threading.RLock()
    n.exiting_yield_odometry = history(moving=True)
    n.exiting_yield_body_pose = None
    n.input_trackers = {'scan': InputHealth(1., 1.), 'pose': InputHealth(2., 2.)}
    scan = LaserScan()
    scan.header = odom(101.2).header
    scan.header.frame_id = 'body'
    scan.angle_min, scan.angle_increment = -math.pi, math.pi/720
    scan.range_min, scan.range_max = .02, 10.
    scan.ranges = [3.]*1441
    n.latest_scan = scan
    n.input_trackers['scan'].receive(scan, 101.2)
    n.input_trackers['pose'].receive(odom(100.), 100.)
    n.input_health = lambda: {k: v.snapshot(101.2, 101.2) for k, v in n.input_trackers.items()}
    n.inputs_valid = lambda: all(v['valid'] for v in n.input_health().values())
    n.door_width = 1.2
    n.world_to_elevator_local = lambda x, y: (x-10., y-21.)
    n.is_near_wall_on_static_map = lambda *a: False
    return n


def test_real_scene_gate_projects_valid_slow_amcl_to_scan_time():
    n = scene_model()
    evidences, _ = n.exiting_yield_scene(101.2, 101.2)
    assert len(evidences) == 1
    assert n.exiting_control_pose() == pytest.approx((10., 20.096, math.pi/2))
    # Static-map reverse checks must use that same pose, not the old AMCL.
    visited = []
    n.is_wall_like_on_static_map = lambda x, y, radius: visited.append((x, y)) or False
    assert n.exiting_map_corridor(np.array([[-.4, 0.]]))
    assert visited[0] == pytest.approx((10., 19.696))


@pytest.mark.parametrize('fault', ['pose_stale', 'odom_missing', 'odom_stale', 'child_frame'])
def test_real_scene_gate_rejects_missing_or_stale_alignment(fault):
    n = scene_model()
    if fault == 'pose_stale': n.input_trackers['pose'].receive(odom(98.), 101.2)
    if fault == 'odom_missing': n.exiting_yield_odometry.samples.clear()
    if fault == 'odom_stale':
        n.exiting_yield_odometry.samples = type(n.exiting_yield_odometry.samples)(
            s for s in n.exiting_yield_odometry.samples if s.stamp <= 100.8)
    if fault == 'child_frame':
        n.exiting_yield_tf = NS(lookup_transform=lambda *a: (_ for _ in ()).throw(ValueError()))
        n.motion_base_frame = 'different_body'
    with pytest.raises(ValueError): n.exiting_yield_scene(101.2, 101.2)
    assert n.exiting_yield_body_pose is None
