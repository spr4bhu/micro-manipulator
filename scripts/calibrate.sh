#!/usr/bin/env bash
# Calibration on the chip.
#   flash    load 2_calibrate first
#   look     motors off, are the encoders there?
#   run      full calibration ("run 2" = only motor 2). MOVES THE HORNS.
#   check    check the saved calibration after a power cycle. MOVES THE HORNS.
set -euo pipefail
. "$(cd "$(dirname "$0")/.." && pwd)/env.sh"
cd "$MICROMANIPULATOR_ROOT"
[ "${1:-}" != flash ] || exec scripts/flash.sh 2_calibrate
[ -x "$MICROMANIPULATOR_PYTHON" ] || { echo "Run scripts/setup.sh first." >&2; exit 1; }
exec "$MICROMANIPULATOR_PYTHON" -m micromanipulator.scripts.calibrate "$@"
