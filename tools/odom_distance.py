#!/usr/bin/env python3
"""/odom の移動距離を測る。Enterで計測開始、もう一度Enterで終了。

使い方:
  python3 odom_distance.py            # /odom を使う
  python3 odom_distance.py /odom      # トピックを指定
"""
import math
import sys
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class OdomDistance(Node):
    def __init__(self, topic):
        super().__init__('odom_distance')
        self.pos = None
        self.create_subscription(Odometry, topic, self.cb, 50)

    def cb(self, msg):
        p = msg.pose.pose.position
        self.pos = (p.x, p.y)


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/odom'
    rclpy.init()
    node = OdomDistance(topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    input(f'{topic} を受信中。スタート位置に置いたら Enter > ')
    if node.pos is None:
        print(f'{topic} が届いていません。ドライバが起動しているか確認してください。')
        return
    start = node.pos
    input('10 m 走らせて止めたら Enter > ')
    end = node.pos
    d = math.hypot(end[0] - start[0], end[1] - start[1])
    print(f'odomの移動距離: {d:.3f} m')

    try:
        real = float(input('巻尺で測った実際の距離 [m] を入力 > '))
    except ValueError:
        real = None
    if real:
        current = 0.6283
        print(f'比（実際 / odom）: {real / d:.4f}')
        print(f'wheel_circumference の候補: {current * real / d:.4f}（今は {current}）')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
