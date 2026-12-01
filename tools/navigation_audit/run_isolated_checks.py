#!/usr/bin/env python3
"""Exercise real DDS, bag TF and map_server lifecycle on localhost domain 169 only.

No robot drivers, Nav2 motion nodes, action clients or velocity publishers are started.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
from time import monotonic

from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
import yaml

from robotbase_waypoint.navigation_guard import NavigationGuard
from robotbase_waypoint.waypoint_follow import WaypointFollower


class Probe(NavigationGuard, Node):
    def __init__(self):
        Node.__init__(self, 'isolated_navigation_probe')
        self.map_frame, self.odom_frame, self.base_frame = 'map', 'robot/odom', 'robot/base_footprint'
        self.tf_edges, self.scans = {}, {}
        self.tf_freshness_sec = .5
        self.tf_buffer = Buffer(node=self)
        self.listener = TransformListener(self.tf_buffer, self)
        self.subscriptions_owned = [
            self.create_subscription(TFMessage, '/tf', self._guard_tf, 100),
            self.create_subscription(LaserScan, '/scan3', self._guard_scan, qos_profile_sensor_data)]
        self.motion_count = 0
        for topic in ['/cmd_vel', '/cmd_vel_nav', '/cmd_vel_direct', '/cmd_vel_smoothed']:
            self.subscriptions_owned.append(self.create_subscription(Twist, topic,
                lambda message: setattr(self, 'motion_count', self.motion_count+1), 10))
        self.maps = []
        self.subscriptions_owned.append(self.create_subscription(OccupancyGrid, '/map',
            lambda m: self.maps.append((m.info.width, m.info.height, m.data[0])),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)))


def complete(node, future, timeout=8.):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.done(), 'service request timed out'
    return future.result()


def change(node, client, transition):
    assert client.wait_for_service(timeout_sec=8.)
    request = ChangeState.Request()
    request.transition.id = transition
    assert complete(node, client.call_async(request)).success


def lifecycle_check(node, output):
    """Set the runtime path, load, cleanup and reconfigure a real map_server."""
    with tempfile.TemporaryDirectory(prefix='robotbase_map_handoff_') as tmp:
        root = Path(tmp)
        for name, pixel in [('atc2', 254), ('atc4', 0)]:
            (root/(name+'.pgm')).write_bytes(b'P5\n10 10\n255\n'+bytes([pixel])*100)
            (root/(name+'.yaml')).write_text(yaml.safe_dump(dict(
                image=name+'.pgm', resolution=.05, origin=[0., 0., 0.], negate=0,
                occupied_thresh=.65, free_thresh=.25, mode='trinary')))
        log = (output/'map_server.log').open('w')
        proc = subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
            '-r', '__node:=map_server', '-p', 'yaml_filename:='+str(root/'atc2.yaml')],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            state = node.create_client(ChangeState, '/map_server/change_state')
            change(node, state, Transition.TRANSITION_CONFIGURE)
            change(node, state, Transition.TRANSITION_ACTIVATE)
            params = AsyncParameterClient(node, '/map_server')
            assert params.wait_for_services(timeout_sec=8.)
            response = complete(node, params.set_parameters([
                Parameter('yaml_filename', value=str(root/'atc4.yaml'))]))
            assert response.results[0].successful
            load = node.create_client(LoadMap, '/map_server/load_map')
            assert load.wait_for_service(timeout_sec=8.)
            response = complete(node, load.call_async(LoadMap.Request(map_url=str(root/'atc4.yaml'))))
            assert response.result == LoadMap.Response.RESULT_SUCCESS and response.map.data[0] == 100
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=.1)
            change(node, state, Transition.TRANSITION_DEACTIVATE)
            change(node, state, Transition.TRANSITION_CLEANUP)
            change(node, state, Transition.TRANSITION_CONFIGURE)
            change(node, state, Transition.TRANSITION_ACTIVATE)
            for _ in range(15):
                rclpy.spin_once(node, timeout_sec=.1)
            assert node.maps[-1] == (10, 10, 100), node.maps
            result = dict(reconfigured_map='atc4', publications=node.maps,
                          motion_messages=node.motion_count)
            assert node.motion_count == 0
            print('map_server configure/cleanup/configure kept atc4: PASS')
            return result
        finally:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8.)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=5.)
            log.close()


def replay_check(bag, offset, duration, output):
    node = Probe()
    node.set_parameters([Parameter('use_sim_time', value=True)])
    # rosbag seeking does not replay static transforms preceding the seek point.
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    while reader.has_next():
        _, data, _ = reader.read_next()
        for tf in deserialize_message(data, TFMessage).transforms:
            node.tf_buffer.set_transform_static(tf, 'offline_original_bag')
    meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    start = meta['starting_time']['nanoseconds_since_epoch']/1e9
    log = (output/(bag.name+'_playback.log')).open('w')
    # Explicit allowlist excludes all velocity, stop, action and initialpose topics.
    proc = subprocess.Popen(['ros2', 'bag', 'play', str(bag), '--start-offset', str(offset),
        '--playback-duration', str(duration), '--clock', '100', '--disable-keyboard-controls',
        '--delay', '1', '--topics', '/tf', '/scan3', '/imu', '/odom', '/odom/filtered'],
        stdout=log, stderr=subprocess.STDOUT)
    rows = []
    deadline = monotonic()+duration+15.
    try:
        while proc.poll() is None and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            t = node.get_clock().now().nanoseconds/1e9-start
            if offset <= t <= offset+duration+1:
                ok, reason = node._tf_health()
                rows.append([t, ok, reason])
        assert proc.poll() == 0, 'bag playback failed or exceeded deadline'
        assert node.motion_count == 0
        assert rows
        (output/(bag.name+'_tf_probe.json')).write_text(json.dumps(rows, indent=2))
        good = [r[0] for r in rows if r[1]]
        if bag.name == '1128_1':
            assert any(592.3 < r[0] < 594.5 and not r[1] for r in rows)
            assert any(t > 596 for t in good), 'TF did not recover after original outage'
        print(bag.name, 'replay PASS; healthy samples', len(good), '/', len(rows),
              '; motion messages', node.motion_count)
        return dict(healthy_samples=len(good), samples=len(rows), motion_messages=node.motion_count)
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=5.)
        log.close()
        node.destroy_node()


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '169', 'only isolated ROS domain 169 is allowed'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'localhost isolation is required'
    parser = argparse.ArgumentParser()
    parser.add_argument('--bags', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    executable = Path('build/robotbase_costmap_plugins/test_acknowledged_static_layer')
    if executable.exists():
        result = subprocess.run([str(executable.resolve())], capture_output=True, text=True, timeout=20.)
        (args.output/'static_layer_test.log').write_text(result.stdout+result.stderr)
        assert result.returncode == 0, 'static layer test failed; see static_layer_test.log'
    with tempfile.TemporaryDirectory(prefix='navigation_health_smoke_') as tmp:
        destination = Path(tmp)/'health'
        subprocess.run(['python3', 'tools/navigation_audit/record_health.py', '--output',
                        str(destination), '--planner', 'absent', '--seconds', '2'], check=True)
        import shutil
        shutil.copyfile(destination/'cpu.csv', args.output/'health_cpu_smoke.csv')
        assert len((destination/'cpu.csv').read_text().splitlines()) > 1
    route_dir = tempfile.TemporaryDirectory(prefix='navigation_follower_smoke_')
    route = Path(route_dir.name)/'route.yaml'
    route.write_text(yaml.safe_dump(dict(waypoints=[dict(
        number=i+1, x=float(i), y=0., angle_radians=0.) for i in range(74)])))
    rclpy.init(args=['--ros-args', '-p', f'waypoint_file:={route}', '-p', 'start_index:=74',
                    '-p', 'navigation_only:=true'])
    follower = WaypointFollower()
    assert follower.index == 73 and follower.stop_on_failure
    assert follower.odom_frame == 'robot/odom' and follower.tf_retry is None
    follower.destroy_node()
    print('installed WaypointFollower initialization at WP74: PASS')
    node = Probe()
    try:
        summary = dict(lifecycle=lifecycle_check(node, args.output))
        node.destroy_node()
        summary['1128_1'] = replay_check(args.bags/'1128_1', 588., 14., args.output)
        summary['1128_2'] = replay_check(args.bags/'1128_2', 1294., 18., args.output)
        (args.output/'isolated_checks.json').write_text(json.dumps(summary, indent=2))
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        route_dir.cleanup()


if __name__ == '__main__':
    main()
