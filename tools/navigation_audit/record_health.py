#!/usr/bin/env python3
"""Record TF receive/stamp timing, sensor headers and ROS process CPU, without commands."""
import argparse
import csv
import json
import os
from pathlib import Path
import re
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage


class HealthRecorder(Node):
    def __init__(self, destination, planner):
        super().__init__('navigation_health_recorder')
        destination.mkdir(parents=True, exist_ok=False)
        self.files = []
        self.writers = {}
        for name, header in {
            'tf': ['wall_monotonic', 'ros_receive', 'parent', 'child', 'stamp',
                   'receive_interval', 'stamp_interval', 'receive_minus_stamp'],
            'sensors': ['wall_monotonic', 'ros_receive', 'topic', 'stamp', 'receive_minus_stamp'],
            'cpu': ['wall_monotonic', 'pid', 'start_ticks', 'node_hint', 'cpu_percent_one_core',
                    'rss_bytes', 'command'],
            'logs': ['wall_monotonic', 'ros_receive', 'log_stamp', 'node', 'level', 'message'],
        }.items():
            f = (destination / (name+'.csv')).open('w')
            self.files.append(f)
            self.writers[name] = csv.writer(f)
            self.writers[name].writerow(header)
        (destination / 'session.json').write_text(json.dumps(dict(
            planner=planner, ros_domain=os.environ.get('ROS_DOMAIN_ID'),
            cpu_unit='100% = one core; composed nodes share PID',
            node_mapping='__node remap when available, else executable; command retained'), indent=2))
        self.last_tf, self.last_cpu = {}, {}
        self.subscriptions_owned = [self.create_subscription(TFMessage, '/tf', self.tf, 200),
                                   self.create_subscription(Log, '/rosout', self.log, 1000)]
        for topic, msg_type in [('/scan3', LaserScan), ('/hokuyo_scan', LaserScan),
                                ('/imu', Imu), ('/odom', Odometry), ('/odom/filtered', Odometry)]:
            self.subscriptions_owned.append(self.create_subscription(
                msg_type, topic, lambda m, t=topic: self.sensor(t, m), qos_profile_sensor_data))
        self.timer = self.create_timer(1., self.cpu)

    def tf(self, message):
        wall, now = monotonic(), self.get_clock().now().nanoseconds / 1e9
        for tf in message.transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
            old = self.last_tf.get(key)
            self.writers['tf'].writerow([wall, now, *key, stamp,
                wall-old[0] if old else '', stamp-old[1] if old else '', now-stamp])
            self.last_tf[key] = wall, stamp

    def sensor(self, topic, message):
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        self.writers['sensors'].writerow([monotonic(), now, topic, stamp, now-stamp])

    def log(self, message):
        self.writers['logs'].writerow([monotonic(), self.get_clock().now().nanoseconds / 1e9,
            message.stamp.sec+message.stamp.nanosec / 1e9, message.name, message.level, message.msg])

    def cpu(self):
        wall = monotonic()
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                command = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
                if not command or not any(word in command for word in (
                    '/ros/', 'ros2', 'planner', 'amcl', 'waypoint', 'ar_path', 'camera', 'ekf',
                    'velodyne', 'pointcloud', 'witmotion', 'roboteq', 'component_container')):
                    continue
                stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
                ticks = int(stat[11]) + int(stat[12])
                start = int(stat[19])
                rss = int(stat[21]) * os.sysconf('SC_PAGE_SIZE')
                key = (proc.name, start)
                previous = self.last_cpu.get(key)
                cpu = ((ticks-previous[1]) / os.sysconf('SC_CLK_TCK') /
                       (wall-previous[0]) * 100) if previous else ''
                match = re.search(r'__node(?::)?=([^\s]+)', command)
                node = match[1] if match else command.split()[0]
                self.writers['cpu'].writerow([wall, proc.name, start, node, cpu, rss, command])
                self.last_cpu[key] = wall, ticks
            except (OSError, ValueError, IndexError):
                continue
        for f in self.files:
            f.flush()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--planner', choices=['present', 'absent'], required=True)
    parser.add_argument('--seconds', type=float, default=0.)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = HealthRecorder(args.output, args.planner)
    started = monotonic()
    try:
        while rclpy.ok() and (not args.seconds or monotonic()-started < args.seconds):
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        for f in node.files:
            f.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
