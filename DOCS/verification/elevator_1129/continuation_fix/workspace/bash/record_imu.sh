#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
IMU_TEST_TOPIC="$(/usr/bin/python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["elevator_imu_monitor"]["ros__parameters"]["imu_topic"])' "$ELEVATOR_TEST_IMU_PARAMS")"
[[ "$IMU_TEST_TOPIC" =~ ^/[a-zA-Z0-9_/]+$ ]] || { echo 'IMUトピックが不正です'; exit 2; }
mkdir -p "$ELEVATOR_TEST_ROOT/records"
IMU_TEST_DIR="$(mktemp -d "$ELEVATOR_TEST_ROOT/records/imu_only_$(date +%Y%m%d_%H%M%S)_XXXX")"
cp "$ELEVATOR_TEST_IMU_PARAMS" "$IMU_TEST_DIR/imu.local.yaml"
cp "$ELEVATOR_TEST_SITE" "$IMU_TEST_DIR/site.yaml"
echo "IMU専用記録: $IMU_TEST_DIR/bag"
exec ros2 bag record -o "$IMU_TEST_DIR/bag" "$IMU_TEST_TOPIC" /elevator_imu_monitor/state /rosout
