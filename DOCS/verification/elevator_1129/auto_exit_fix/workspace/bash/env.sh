#!/usr/bin/env bash
# ROS_DOMAIN_IDを明示し、Gazebo用の環境から実機へ混線させない。
set -eo pipefail
ELEVATOR_TEST_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ELEVATOR_TEST_ROOT
ELEVATOR_TEST_EXPORTS="$(/usr/bin/python3 "$ELEVATOR_TEST_ROOT/tools/configure.py" env)" || return 2
eval "$ELEVATOR_TEST_EXPORTS"
if [[ -n "${ROS_DOMAIN_ID:-}" && "$ROS_DOMAIN_ID" != "$ELEVATOR_TEST_DOMAIN" ]]; then
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID と site.yaml=$ELEVATOR_TEST_DOMAIN が不一致。新しい端末を開いてください。" >&2
    return 2
fi
source /opt/ros/jazzy/setup.bash
if [[ ! -f "$ELEVATOR_TEST_ROBOT_WS/install/local_setup.bash" ]]; then
    echo "ロボット側を先にビルドしてください: $ELEVATOR_TEST_ROBOT_WS" >&2
    return 2
fi
source "$ELEVATOR_TEST_ROBOT_WS/install/local_setup.bash"
if [[ -f "$ELEVATOR_TEST_ROOT/install/local_setup.bash" ]]; then
    source "$ELEVATOR_TEST_ROOT/install/local_setup.bash"
fi
export ROS_DOMAIN_ID="$ELEVATOR_TEST_DOMAIN"
export ROS_LOG_DIR="$ELEVATOR_TEST_ROOT/log/ros"
mkdir -p "$ROS_LOG_DIR"

