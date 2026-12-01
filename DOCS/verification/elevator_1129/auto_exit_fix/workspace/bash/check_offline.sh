#!/usr/bin/env bash
# No ROS context, services, subscriptions, playback or robot motion are started.
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/elevator_space_navigation:$PWD/src/elevator_imu_monitor:${PYTHONPATH:-}"
python3 tools/configure.py check
for script in bash/*.sh; do bash -n "$script"; done
# ROS launch_testing auto-collection imports modules outside pytest's normal
# skip handling. These tests use messages and fake endpoints, not launch tests.
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests src/elevator_space_navigation/test src/elevator_imu_monitor/test
