#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
cd "$ELEVATOR_TEST_ROOT"
colcon build --base-paths src --symlink-install --packages-select elevator_space_navigation elevator_imu_monitor

