#!/usr/bin/env bash
# Builds one firmware app and loads it into the ESP32. Usage: scripts/flash.sh 3_servo
set -euo pipefail
app="${1:?usage: scripts/flash.sh 1_encoders|2_calibrate|3_servo|4_stage}"
. "$(cd "$(dirname "$0")/.." && pwd)/env.sh"
[ -n "$MICROMANIPULATOR_PORT" ] || { echo "No ESP32 found. Plug in the USB cable." >&2; exit 1; }
[ -f "$IDF_PATH/export.sh" ] || { echo "Run scripts/setup.sh first." >&2; exit 1; }
. "$IDF_PATH/export.sh" >/dev/null
cd "$MICROMANIPULATOR_ROOT/firmware/$app"
idf.py -p "$MICROMANIPULATOR_PORT" flash
