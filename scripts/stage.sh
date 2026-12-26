#!/usr/bin/env bash
# The stage in x, y and z, with the rods on.
#   flash          load 4_stage first
#   look           motors off: encoders and horn angles
#   centre         finds the horns, takes the stage to the middle, holds 10 s. MOVES THE STAGE.
#   grow           a bigger box each time: 0.5, 1, 2 ... 5 mm. MOVES THE STAGE.
#   move x y z     to one place in mm. MOVES THE STAGE.
set -euo pipefail
. "$(cd "$(dirname "$0")/.." && pwd)/env.sh"
cd "$MICROMANIPULATOR_ROOT"
[ "${1:-}" != flash ] || exec scripts/flash.sh 4_stage
[ -x "$MICROMANIPULATOR_PYTHON" ] || { echo "Run scripts/setup.sh first." >&2; exit 1; }
exec "$MICROMANIPULATOR_PYTHON" -m micromanipulator.scripts.stage "$@"
