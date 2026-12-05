"""Foot-level returns use their own origin and cannot silently go stale."""
import time
from types import SimpleNamespace as NS

import pytest
from sensor_msgs.msg import LaserScan

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff


def model(stamp=100.0):
    scan = LaserScan()
    scan.header.frame_id = 'robot/hokuyo_link'
    scan.header.stamp.sec = int(stamp)
    scan.header.stamp.nanosec = int((stamp-int(stamp))*1e9)
    scan.angle_min = 0.0
    scan.angle_increment = 0.1
    scan.range_min = 0.05
    scan.range_max = 5.0
    scan.ranges = [1.0, float('inf'), float('nan')]
    node = NS(hokuyo_scan_topic='/hokuyo_scan', latest_hokuyo_scan=scan,
              latest_hokuyo_receipt=time.monotonic(), hokuyo_scan_max_age_sec=0.5,
              hokuyo_origin_x=0.196, hokuyo_origin_y=0.0, hokuyo_origin_yaw=0.0,
              robot_x=0.0, robot_y=0.0, robot_yaw=0.0,
              observation_guard_enabled=False, last_hokuyo_obstacle_points=[],
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=100_100_000_000)),
              is_inside_elevator=lambda x,y: True,
              is_near_wall_on_static_map=lambda *args: False)
    return node


def test_hokuyo_returns_are_shifted_from_base_origin():
    node = model()
    points = ElevatorEntryMapDiff.get_hokuyo_obstacles(node)
    assert len(points) == 1
    assert points[0] == pytest.approx((1.196, 0.0))
    assert node.last_hokuyo_obstacle_points == points


def test_stale_hokuyo_is_rejected():
    node = model(stamp=99.0)
    with pytest.raises(ValueError, match='HOKUYO_STALE'):
        ElevatorEntryMapDiff.get_hokuyo_obstacles(node)


def test_wrong_hokuyo_frame_is_rejected():
    node = model()
    node.latest_hokuyo_scan.header.frame_id = 'robot/lidar_link'
    with pytest.raises(ValueError, match='HOKUYO_FRAME_MISMATCH'):
        ElevatorEntryMapDiff.get_hokuyo_obstacles(node)


def test_scans_from_different_times_are_not_fused():
    node = model()
    node.latest_scan = NS(header=NS(stamp=NS(sec=99, nanosec=700_000_000)))
    with pytest.raises(ValueError, match='HOKUYO_SCAN_TIME_MISMATCH'):
        ElevatorEntryMapDiff.get_hokuyo_obstacles(node)


def test_candidate_obstacles_include_both_scans():
    node = model()
    upper = LaserScan()
    upper.header.stamp.sec = 100
    upper.angle_min = 0.0
    upper.angle_increment = 0.1
    upper.range_min = 0.05
    upper.range_max = 5.0
    upper.ranges = [2.0]
    node.latest_scan = upper
    node.use_unknown_shadow = False
    node.get_hokuyo_obstacles = lambda: ElevatorEntryMapDiff.get_hokuyo_obstacles(node)
    obstacles, shadows = ElevatorEntryMapDiff.get_dynamic_obstacles(node)
    assert obstacles == pytest.approx([(2.0, 0.0), (1.196, 0.0)])
    assert shadows == []
