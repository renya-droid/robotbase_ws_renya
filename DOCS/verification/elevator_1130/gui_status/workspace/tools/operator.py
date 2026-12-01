"""Explicit terminal operations; no floor approval is ever generated automatically."""
import argparse
import json
import select
import sys
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from configure import ROOT, load_site, validate
from operator_protocol import confirmation


class Operator(Node):
    def __init__(self):
        super().__init__('elevator_test_operator')
        self.state = None
        self.received = 0.
        self.subscription = self.create_subscription(String, '/elevator_entry_state', self.observe, 10)

    def observe(self, msg):
        try:
            self.state = json.loads(msg.data)
            self.received = time.monotonic()
        except (ValueError, TypeError):
            self.state = None

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def fresh_state(self):
        deadline = time.monotonic()+5
        previous = self.received
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            if self.received > previous:
                return self.state
        raise ValueError('入退室ノードの新しい状態を受信できません')

    def publish_connected(self, publisher, packet):
        deadline = time.monotonic()+3
        while not publisher.get_subscription_count():
            if time.monotonic() > deadline:
                raise ValueError('指令の受信ノードがありません')
            rclpy.spin_once(self, timeout_sec=.1)
        publisher.publish(String(data=packet))
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=.1)

    def audit(self, action, **details):
        directory = ROOT / 'records'
        directory.mkdir(exist_ok=True)
        with (directory/'operator.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(stamp_ros=self.now(), action=action, **details), ensure_ascii=False)+'\n')

    def human_prompt(self, prompt):
        if not sys.stdin.isatty():
            raise ValueError('人が操作する端末から実行してください')
        print(prompt, flush=True)
        while True:
            rclpy.spin_once(self, timeout_sec=.1)
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.readline().strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['status', 'start', 'confirm-floor', 'confirm-exit', 'release-exit', 'stop', 'takeover', 'preflight'])
    action = parser.parse_args().action
    if action in ('start', 'confirm-floor', 'confirm-exit', 'release-exit'):
        validate()
    rclpy.init()
    node = Operator()
    try:
        if action == 'preflight':
            deadline = time.monotonic()+3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            names = [n for n, _ in node.get_node_names_and_namespaces()]
            duplicate = set(names) & {'elevator_entry_map_diff', 'elevator_door_node', 'elevator_imu_monitor', 'elevator_door_arrival'}
            if duplicate or any(n.startswith('elevator_door_ev') for n in names):
                raise ValueError(f'既存のエレベーターノードを先に終了してください: {duplicate}')
            print('既存制御ノードとの重複なし。実行時のセンサー・mux確認は制御ノードが行います。')
        elif action == 'stop':
            publisher = node.create_publisher(String, '/elevator_manual_command', 10)
            node.audit('stop_requested')
            node.publish_connected(publisher, 'stop')
            print('停止要求を送信しました。停止状態を確認してください。物理非常停止の代わりではありません。')
        elif action == 'takeover':
            state = node.fresh_state()
            safety = state.get('safety') or {}
            if not safety.get('stop_latched') or state.get('nav_unresolved'):
                raise ValueError('停止保持とNav2の終端を確認できません。先に status を確認してください')
            if node.human_prompt('自動入退室を終了し、キー操作に切り替えます。周囲と車体の停止を確認して TAKEOVER と入力:') != 'TAKEOVER':
                raise ValueError('キー操作への切替を中止しました')
            state = node.fresh_state()
            safety = state.get('safety') or {}
            if not safety.get('stop_latched') or state.get('nav_unresolved'):
                raise ValueError('停止状態が変わりました。切替は送信しません')
            publisher = node.create_publisher(String, '/elevator_manual_command', 10)
            node.audit('operator_handoff_requested', session_id=state.get('session_id'))
            node.publish_connected(publisher, 'operator_takeover')
            state = node.fresh_state()
            if not (state.get('safety') or {}).get('operator_handoff'):
                raise ValueError('切替を確認できません。status と停止理由を確認してください')
            print('キー操作へ切り替えました。自動入退室は終了しました。')
        elif action == 'status':
            print(json.dumps(node.fresh_state(), ensure_ascii=False, indent=2))
        elif action == 'release-exit':
            state=node.fresh_state()
            if state.get('phase')!='ARRIVAL_HOLD' or state.get('arrival_exit_mode')!='manual':
                raise ValueError('manualモードの到着確認完了待機ではありません')
            identity=((state.get('lift_cycle') or {}).get('arrival_id'),state.get('session_id'))
            print(json.dumps(state.get('arrival_exit_preview'),ensure_ascii=False,indent=2))
            if node.human_prompt('到着階・地図・LaserScan整合・退出先を確認して EXIT と入力（退出走行を許可）:')!='EXIT':
                raise ValueError('退出を中止しました')
            state=node.fresh_state()
            if identity!=((state.get('lift_cycle') or {}).get('arrival_id'),state.get('session_id')):
                raise ValueError('到着IDが変わりました')
            client=node.create_client(Trigger,'/elevator_arrival_exit')
            if not client.wait_for_service(timeout_sec=3):raise ValueError('退出許可サービスがありません')
            node.audit('arrival_exit_release_requested',arrival_id=identity[0])
            future=client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node,future,timeout_sec=5)
            if not future.done():raise ValueError('応答不明です。再送せず状態を確認してください')
            reply=future.result();node.audit('arrival_exit_release_response',success=reply.success,message=reply.message)
            print(reply.message)
            if not reply.success:return 2
        elif action == 'start':
            if node.human_prompt('走行を開始します。待機位置・安全・非常停止を確認し START と入力（その他は中止）:') != 'START':
                raise ValueError('開始を中止しました')
            state = node.fresh_state()
            if state.get('enabled') or state.get('nav_unresolved') or state.get('shutdown_requested'):
                raise ValueError('既に動作中、または終了処理中です')
            if (state.get('safety') or {}).get('doorway_region') != 'OUTSIDE':
                raise ValueError('車体全体がドア外にありません')
            client = node.create_client(Trigger, '/elevator_cycle_start')
            if not client.wait_for_service(timeout_sec=3):
                raise ValueError('開始サービスがありません')
            node.audit('cycle_start_requested')
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done():
                raise ValueError('開始応答が不明です。再送せず status を確認してください')
            reply = future.result()
            node.audit('cycle_start_response', success=reply.success, message=reply.message)
            print(f'accepted={reply.success}: {reply.message}')
            if not reply.success:
                return 2
        elif action in ('confirm-floor', 'confirm-exit'):
            floor = load_site().get('destination_floor', '').strip()
            state = node.fresh_state()
            packet = confirmation(state, node.now(), floor)
            identity = tuple(packet[k] for k in ('operation_id', 'leg_id', 'arrival_id'))
            publisher = node.create_publisher(String, '/elevator_floor_confirmation', 10)
            answer = floor or 'EXIT'
            prompt = (f'実際に目的階 {floor} ですか。' if floor else '実際にエレベーターが停止し、退出してよいことを確認してください。')
            exit_mode=state.get('arrival_exit_mode','auto')
            next_action=('承認後は到着地図と初期位置を設定して待機し、退出しません。' if exit_mode in ('map_only','preview')
                         else '承認後は地図切替を確認して待機し、退出には別途release-exitが必要です。' if exit_mode=='manual'
                         else '承認後は開扉条件が揃うと自動退出します。')
            prompt += next_action+f' {answer} と入力（その他は中止）:'
            if node.human_prompt(prompt) != answer:
                raise ValueError('承認を中止しました')
            packet = confirmation(node.fresh_state(), node.now(), floor)
            if identity != tuple(packet[k] for k in ('operation_id', 'leg_id', 'arrival_id')):
                raise ValueError('入力中に到着IDが変わりました。最初からやり直してください')
            # Discover first, then take a fresh snapshot immediately before publication.
            deadline = time.monotonic()+3
            while not publisher.get_subscription_count() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            if not publisher.get_subscription_count():
                raise ValueError('承認の受信ノードがありません')
            packet = confirmation(node.fresh_state(), node.now(), floor)
            if identity != tuple(packet[k] for k in ('operation_id', 'leg_id', 'arrival_id')):
                raise ValueError('到着IDが変わりました')
            node.audit('human_floor_confirmation_sent', packet=packet)
            publisher.publish(String(data=json.dumps(packet)))
            deadline = time.monotonic()+5
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                cycle = (node.state or {}).get('lift_cycle') or {}
                if cycle.get('operation_id') == identity[0] and cycle.get('arrival_id') == identity[2] and cycle.get('confirmed') is True:
                    node.audit('human_floor_confirmation_accepted', packet=packet)
                    print('目的階確認を受理しました。'+next_action)
                    break
            else:
                raise ValueError('承認の受理を確認できません。status を確認してください')
        return 0
    except (ValueError, OSError, KeyError, TypeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
