#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec 9>"/tmp/elevator_imu_monitor_${ROS_DOMAIN_ID}.lock"
flock -n 9 || { echo '単独IMU監視は既に起動中です。'; exit 2; }
IMU_EXISTING_NODES="$(timeout 8s ros2 node list)" || { echo 'ノード一覧を確認できないため起動を中止します。'; exit 2; }
if printf '%s\n' "$IMU_EXISTING_NODES" | /usr/bin/python3 -c 'import sys;sys.exit(0 if "/elevator_imu_monitor" in sys.stdin.read().splitlines() else 1)'; then
    echo '既存のIMU監視ノードを使用してください。二重起動しません。'
    exit 0
fi
exec "$ELEVATOR_TEST_ROOT/install/elevator_imu_monitor/lib/elevator_imu_monitor/monitor" --ros-args --params-file "$ELEVATOR_TEST_IMU_PARAMS"
