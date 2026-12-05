"""Verify the running elevator controller before an elevator waypoint route moves."""

import argparse
import hashlib
import json
import re
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile')
    parser.add_argument('bank_file')
    args = parser.parse_args()

    rclpy.init()
    node = Node('elevator_waypoint_preflight')
    latest = []
    node.create_subscription(String, '/elevator_entry_state',
                             lambda message: latest.append(message.data), 10)
    try:
        deadline = time.monotonic() + 7.0
        while not latest and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not latest:
            raise ValueError('エレベーター制御ノードが応答しません。操作GUIで同じ環境の①制御ノードを起動してください')
        state = json.loads(latest[-1])
        manifest_path = state.get('run_manifest_path')
        if not manifest_path:
            raise ValueError('起動中の制御ノードの環境設定を確認できません')
        manifest = json.loads(Path(manifest_path).read_text())
        active_profile = manifest.get('profile')
        active_bank = manifest.get('effective_entry', {}).get('elevator_bank_config')
        if active_profile != args.profile or Path(active_bank or '').resolve() != Path(args.bank_file).resolve():
            raise ValueError(f'起動中の制御環境は {active_profile} です。{args.profile} で制御ノードを起動し直してください')
        bank_path = Path(args.bank_file).resolve()
        recorded_bank = manifest.get('files', {}).get(str(bank_path), {})
        current_sha256 = hashlib.sha256(bank_path.read_bytes()).hexdigest()
        if recorded_bank.get('sha256') != current_sha256:
            raise ValueError('起動後に複数基設定が変更されました。操作GUIの制御ノードを終了し、①で再起動してください')
        if state.get('phase') != 'WAIT_START' or state.get('enabled') or state.get('shutdown_requested'):
            raise ValueError(f'制御ノードは開始待ちではありません: {state.get("phase")}')
        try:
            nav2_timeout = subprocess.check_output(
                ['ros2', 'param', 'get', '/bt_navigator', 'default_server_timeout'],
                text=True, stderr=subprocess.STDOUT, timeout=8)
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError) as error:
            raise ValueError(f'Nav2の応答待ち設定を確認できません: {error}') from error
        match = re.search(r'Integer value is:\s*(\d+)', nav2_timeout)
        if not match or int(match.group(1)) < 2000:
            raise ValueError('Nav2が旧応答待ち設定で起動中です。Nav2を終了して再起動してください')
        print(f'エレベーター制御ノード起動確認OK: {active_profile} / {state["phase"]}', flush=True)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, f'エレベーター連携の開始前確認NG: {error}\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
