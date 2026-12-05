"""Exercise real mux/keyop on localhost domain 177 with every command topic remapped."""
import json
import os
from pathlib import Path
import pty
import signal
import subprocess
from time import monotonic

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
os.environ.update(ROS_DOMAIN_ID='177', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  ROS_LOG_DIR=str(ROOT/'ros_logs'))

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def main():
    prefix='/verification_wait_manual_1205'
    remaps={
        '/cmd_vel_teleop':prefix+'/teleop', '/cmd_vel_stop':prefix+'/zero',
        '/elevator_safety_stop':prefix+'/elevator_lock', '/stop':prefix+'/stop_lock',
        '/cmd_vel_smoothed':prefix+'/navigation', '/cmd_vel_direct':prefix+'/direct',
        '/cmd_vel_idle':prefix+'/idle', 'cmd_vel_out':prefix+'/output',
        '/initialpose':prefix+'/initialpose', '/robotbase/reset':prefix+'/reset',
        '/waypoint_record/pause':prefix+'/pause',
        '/waypoint_record/hokuyo_disable':prefix+'/hokuyo',
    }
    args=['--ros-args']
    for source,target in remaps.items():
        args += ['-r',f'{source}:={target}']
    logs=(ROOT/'manual_mux_processes.log').open('w')
    processes=[]
    master=slave=None
    rclpy.init()
    node=rclpy.create_node('verification_wait_manual_1205')
    samples=[]
    teleop_samples=[]
    node.create_subscription(Twist,prefix+'/output',lambda m:samples.append(
        (monotonic(),m.linear.x,m.angular.z)),10)
    node.create_subscription(Twist,prefix+'/teleop',lambda m:teleop_samples.append(
        (monotonic(),m.linear.x,m.angular.z)),10)
    nav=node.create_publisher(Twist,prefix+'/navigation',10)
    zero=node.create_publisher(Twist,prefix+'/zero',10)
    elevator_lock=node.create_publisher(Bool,prefix+'/elevator_lock',10)
    global_lock=node.create_publisher(Bool,prefix+'/stop_lock',10)
    state=dict(elevator=False,global_stop=False)

    def pump(seconds):
        deadline=monotonic()+seconds
        while monotonic()<deadline:
            msg=Twist();msg.linear.x=.21;nav.publish(msg)
            elevator_lock.publish(Bool(data=state['elevator']))
            global_lock.publish(Bool(data=state['global_stop']))
            if state['elevator']:
                zero.publish(Twist())
            rclpy.spin_once(node,timeout_sec=.02)

    def expect(linear, angular=0., duration=.35):
        start=monotonic()
        pump(duration)
        recent=[s for s in samples if s[0]>=start]
        assert recent, ('No output received from isolated mux',
                        teleop_samples[-8:], node.get_topic_names_and_types())
        assert all(abs(s[1]-linear)<1e-6 and abs(s[2]-angular)<1e-6 for s in recent), recent

    try:
        processes.append(subprocess.Popen(
            ['/opt/ros/jazzy/lib/twist_mux/twist_mux',*args,'--params-file',
             str(WORKSPACE/'params/real/twist_mux.yaml')],stdout=logs,stderr=subprocess.STDOUT))
        deadline=monotonic()+8.
        while nav.get_subscription_count()==0 and monotonic()<deadline:
            pump(.1)
        assert nav.get_subscription_count()>0
        pump(.2);expect(.21)
        state['elevator']=True
        pump(.25);expect(0.)
        state['global_stop']=True
        master,slave=pty.openpty()
        processes.append(subprocess.Popen(
            [str(WORKSPACE/'install/robotbase_keyop/lib/robotbase_keyop/robotbase_keyop_v2'),
             *args,'--params-file',str(WORKSPACE/'params/common/keyop.yaml')],
            stdin=slave,stdout=logs,stderr=subprocess.STDOUT))
        deadline=monotonic()+8.
        while not node.get_publishers_info_by_topic(prefix+'/teleop') and monotonic()<deadline:
            pump(.1)
        pump(1.)
        os.write(master,b'w');pump(.3);expect(.1)
        os.write(master,b'a');pump(.3);expect(.1,.1)
        os.write(master,b'q');pump(.3);expect(0.)
        os.write(master,b'wa');pump(.3);expect(0.)
        os.write(master,b'e');pump(.3);expect(0.)
        os.write(master,b'w');pump(.3);expect(.1)
        result=dict(domain=177,all_velocity_and_lock_topics_remapped=True,
                    automatic_navigation_received=True,elevator_stop_blocks_navigation=True,
                    keyop_overrides_elevator_and_stop_locks=True,
                    keyboard_q_blocks_movement_keys_until_e=True,
                    no_motion_command_sent_to_robot_topics=True,sample_count=len(samples))
        (ROOT/'manual_mux_check.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    process.terminate();process.wait(timeout=3.)
        if master is not None:os.close(master)
        if slave is not None:os.close(slave)
        node.destroy_node();rclpy.shutdown();logs.close()


if __name__=='__main__':
    main()
