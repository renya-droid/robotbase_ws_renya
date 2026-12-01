#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
python3 "$ELEVATOR_TEST_ROOT/tools/rviz_bank_preview.py" &
preview_pid=$!
trap 'kill "$preview_pid" 2>/dev/null || true; wait "$preview_pid" 2>/dev/null || true' EXIT
rviz2 -d "$ELEVATOR_TEST_ROOT/src/elevator_space_navigation/rviz/elevator_geometry.rviz"
