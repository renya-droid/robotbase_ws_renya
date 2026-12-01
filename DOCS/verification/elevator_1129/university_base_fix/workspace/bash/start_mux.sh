#!/usr/bin/env bash
# 既存muxを終了し、車体停止を確認した後に使用。2組のmuxを同時起動しない。
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
if ros2 node list 2>/dev/null | /usr/bin/python3 -c 'import sys;sys.exit(0 if "/twist_mux" in sys.stdin.read().splitlines() else 1)'; then
    echo '既存の /twist_mux が起動しています。二重起動を拒否します。' >&2
    exit 2
fi
exec ros2 launch robotbase_bringup twist_mux.launch.py "params_file:=$ELEVATOR_TEST_MUX"
