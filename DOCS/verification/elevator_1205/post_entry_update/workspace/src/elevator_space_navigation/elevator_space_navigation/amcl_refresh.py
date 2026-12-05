"""Request real AMCL scan updates when its pose stream becomes quiet.

Never republish or re-stamp old poses, and never publish motion commands.
"""

import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_srvs.srv import Empty


class AmclRefresh(Node):
    def __init__(self):
        super().__init__('elevator_amcl_refresh')
        self.last_pose_at = None
        self.pending = None
        self.request_at = None
        self.client = self.create_client(Empty, '/request_nomotion_update')
        self.subscription = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.timer = self.create_timer(
            0.25, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_pose(self, _message):
        self.last_pose_at = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if self.pending is not None:
            if not self.pending.done():
                if now - self.request_at < 2.0:
                    return
                self.client.remove_pending_request(self.pending)
                self.pending.cancel()
                self.pending = None
                self.request_at = now
                return
            try:
                self.pending.result()
            except Exception as error:
                self.get_logger().warning(f'AMCL refresh failed: {error}')
            self.pending = None
        if self.last_pose_at is not None and now - self.last_pose_at < 0.5:
            return
        if self.request_at is not None and now - self.request_at < 0.25:
            return
        if self.client.service_is_ready():
            self.request_at = now
            self.pending = self.client.call_async(Empty.Request())


def main(args=None):
    rclpy.init(args=args)
    node = AmclRefresh()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
