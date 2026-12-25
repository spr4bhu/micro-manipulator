#!/usr/bin/env bash
# Encoder tests, motors off.
#   flash    load 1_encoders first
#   watch    live angles
#   soak     10 min untouched, counts lost readings
#   turn     turn each horn by hand, left to right ("turn 2" = only motor 2)
#   plug     pull and refit each encoder plug when told ("plug 2" = only encoder 2)
set -euo pipefail
. "$(cd "$(dirname "$0")/.." && pwd)/env.sh"
cd "$MICROMANIPULATOR_ROOT"
[ "${1:-}" != flash ] || exec scripts/flash.sh 1_encoders
[ -x "$MICROMANIPULATOR_PYTHON" ] || { echo "Run scripts/setup.sh first." >&2; exit 1; }
exec "$MICROMANIPULATOR_PYTHON" -m micromanipulator.scripts.encoders "$@"
