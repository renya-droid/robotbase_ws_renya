#!/usr/bin/env python3
"""Publish configured bank geometry for RViz without starting robot control."""
from pathlib import Path
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from configure import profile_dir, profile_paths
from elevator_space_navigation.elevator_bank_ros import bank_geometry_markers


class BankPreview(Node):
    def __init__(self, elevators, door_params):
        super().__init__('elevator_bank_rviz_preview')
        self.elevators = {e['id']: e for e in elevators}
        self.door_params = door_params
        self.last_control_state_at = None
        self.preview_visible = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(
            MarkerArray, '/elevator_bank/geometry_preview_markers', qos)
        self.create_subscription(String, '/elevator_entry_state',
                                 self.control_state, 10)
        self.timer = self.create_timer(2.0, self.publish_markers)
        self.publish_markers()

    def control_state(self, _message):
        self.last_control_state_at = time.monotonic()

    def publish_markers(self):
        if (self.last_control_state_at is not None
                and time.monotonic() - self.last_control_state_at < 4.0):
            if self.preview_visible:
                marker = Marker()
                marker.action = Marker.DELETEALL
                self.publisher.publish(MarkerArray(markers=[marker]))
                self.preview_visible = False
            return
        markers = bank_geometry_markers(
            self.elevators, None, self.get_clock().now().to_msg(),
            door_detection_x_margin=self.door_params.get('door_detection_x_margin', 0.12),
            door_closed_band=self.door_params.get('door_closed_band', 0.15),
            door_open_depth=self.door_params.get('door_open_depth', 0.40))
        self.publisher.publish(MarkerArray(markers=markers))
        self.preview_visible = True


def main():
    config = yaml.safe_load(profile_paths()['entry.local.yaml'].read_text())
    entry = config['elevator_entry_map_diff']['ros__parameters']
    bank_file = entry.get('elevator_bank_config')
    if not bank_file:
        return
    path = Path(bank_file).expanduser()
    if not path.is_absolute():
        path = profile_dir() / path
    bank = yaml.safe_load(path.read_text())
    rclpy.init()
    node = BankPreview(bank['elevators'],
                       config['elevator_door_node']['ros__parameters'])
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
