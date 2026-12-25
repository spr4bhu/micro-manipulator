#!/usr/bin/env bash
# Closed loop.
#   flash    load 3_servo first
#   look     motors off, are the encoders there?
#   test 3   one motor: accuracy from both sides, small steps, holding still. MOVES THE HORN.
#   all      all three together. MOVES THE HORNS.
#   sweep    5 to 79 deg and back, 5 times ("sweep 2" = only motor 2). MOVES THE HORNS.
set -euo pipefail
. "$(cd "$(dirname "$0")/.." && pwd)/env.sh"
cd "$MICROMANIPULATOR_ROOT"
[ "${1:-}" != flash ] || exec scripts/flash.sh 3_servo
[ -x "$MICROMANIPULATOR_PYTHON" ] || { echo "Run scripts/setup.sh first." >&2; exit 1; }
exec "$MICROMANIPULATOR_PYTHON" -m micromanipulator.scripts.servo "$@"
