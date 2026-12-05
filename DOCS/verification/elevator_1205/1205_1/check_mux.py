"""Check current mux lock behavior on isolated topics with no hardware nodes."""
import json
import os
from pathlib import Path
import subprocess
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

root = Path(__file__).resolve().parent
os.environ.update(ROS_DOMAIN_ID='178', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  ROS_LOG_DIR=str(root/'ros_logs'))


def main():
    prefix = '/verification_1205_1'
    remaps = {'cmd_vel_out': 'output', '/cmd_vel_smoothed': 'nav',
              '/cmd_vel_teleop': 'teleop', '/cmd_vel_stop': 'zero',
              '/cmd_vel_direct': 'direct', '/cmd_vel_idle': 'idle',
              '/stop': 'stop', '/elevator_safety_stop': 'elevator_lock'}
    args = ['--ros-args', '--params-file', str(root.parents[3]/'params/real/twist_mux.yaml')]
    for source, target in remaps.items():
        args.extend(['-r', f'{source}:={prefix}/{target}'])
    rclpy.init()
    node = rclpy.create_node('offline_mux_verification')
    nav = node.create_publisher(Twist, prefix+'/nav', 10)
    direct = node.create_publisher(Twist, prefix+'/direct', 10)
    stop = node.create_publisher(Bool, prefix+'/stop', 10)
    lift = node.create_publisher(Bool, prefix+'/elevator_lock', 10)
    teleop = node.create_publisher(Twist, prefix+'/teleop', 10)
    speeds = []
    node.create_subscription(Twist, prefix+'/output', lambda m: speeds.append(m.linear.x), 10)
    command = Twist()
    command.linear.x = .17

    def measure(duration, *, holding=False, manual=False):
        speeds.clear()
        deadline = monotonic()+duration
        while monotonic()<deadline:
            nav.publish(command)
            if holding:
                direct.publish(Twist())
                stop.publish(Bool(data=True))
            if manual:
                msg=Twist()
                msg.linear.x=.10
                teleop.publish(msg)
            rclpy.spin_once(node, timeout_sec=.025)
        return sorted(set(round(x,3) for x in speeds))

    with (root/'isolated_mux.log').open('w') as log, subprocess.Popen(
            ['/opt/ros/jazzy/lib/twist_mux/twist_mux', *args], stdout=log,
            stderr=subprocess.STDOUT) as proc:
        try:
            deadline = monotonic()+8
            while (not all(p.get_subscription_count() for p in (nav,stop,lift,teleop,direct))
                   or not node.count_publishers(prefix+'/output')) and monotonic()<deadline:
                rclpy.spin_once(node, timeout_sec=.04)
            assert all(p.get_subscription_count() for p in (nav,stop,lift,teleop,direct))
            results = {'no_lock_samples_at_startup':measure(.6)}
            results['initial_stop_true']=measure(.6, holding=True)
            stop.publish(Bool(data=False))
            measure(.65)
            results['stop_false_no_elevator_samples']=measure(.5)
            lift.publish(Bool(data=True))
            measure(.2)
            node.destroy_publisher(lift)
            results['elevator_lock_true_publisher_gone']=measure(.7)
            results['teleop_with_elevator_lock']=measure(.5, manual=True)
            (root/'isolated_mux.json').write_text(json.dumps(results, indent=2)+'\n')
            print(json.dumps(results, indent=2))
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
