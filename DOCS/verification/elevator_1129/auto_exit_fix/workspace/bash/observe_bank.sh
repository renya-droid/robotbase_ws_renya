#!/usr/bin/env bash
# One door observer per configured cabin. No EntryNode, Nav2 goal, or motor command.
set -eo pipefail
if [[ -z "${ELEVATOR_PROFILE:-}" ]]; then
    echo 'ELEVATOR_PROFILE に複数基の環境名を指定してください' >&2
    exit 2
fi
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
/usr/bin/python3 "$ELEVATOR_TEST_ROOT/tools/configure.py" draft-check
echo '設定した基数のドア観測のみ起動します。制御ノードと走行指令は起動しません。'
exec ros2 launch "$ELEVATOR_TEST_ROOT/tools/observe_bank.launch.py"
