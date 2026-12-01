#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
/usr/bin/python3 "$ELEVATOR_TEST_ROOT/tools/configure.py" check
/usr/bin/python3 -m elevator_space_navigation.runtime_preflight \
  "$ELEVATOR_TEST_ROOT" "$ELEVATOR_TEST_PARAMS" "$ELEVATOR_TEST_MUX"
# 1実機Domainにつきこのセットは1組。既存ノードの有無も読み取り確認する。
exec 9>"/tmp/elevator_real_test_${ROS_DOMAIN_ID}.lock"
flock -n 9 || { echo 'このDomainで検証セットは既に起動中です'; exit 2; }
/usr/bin/python3 "$ELEVATOR_TEST_ROOT/tools/operator.py" preflight
exec ros2 launch "$ELEVATOR_TEST_ROOT/tools/real_test.launch.py"

