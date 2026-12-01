#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec /usr/bin/python3 -u "$ELEVATOR_TEST_ROOT/tools/record_elevator_bag.py"
