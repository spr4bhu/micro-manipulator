#!/usr/bin/env bash
# Installs everything: ESP-IDF 5.5 and the Python package. Safe to run again.
#   scripts/setup.sh          firmware and tools
#   scripts/setup.sh --cad    also what hardware/cad/src needs (Python 3.12)
set -euo pipefail
. "$(cd "$(dirname "$0")/.." && pwd)/env.sh"
cd "$MICROMANIPULATOR_ROOT"
IDF_VERSION="v5.5"

missing=""
for tool in git cmake ninja python3; do
  command -v "$tool" >/dev/null || missing="$missing $tool"
done
if [ -n "$missing" ]; then
  echo "Missing:$missing" >&2
  if [ "$(uname -s)" = Darwin ]; then
    echo "Install with: brew install git cmake ninja python" >&2
  else
    echo "Install with: sudo apt install git cmake ninja-build python3 python3-venv libusb-1.0-0" >&2
  fi
  exit 1
fi

echo "Python package"
[ -x "$MICROMANIPULATOR_PYTHON" ] || python3 -m venv .venv
"$MICROMANIPULATOR_PYTHON" -m pip install --quiet --upgrade pip
"$MICROMANIPULATOR_PYTHON" -m pip install --quiet --editable .

echo "ESP-IDF in $IDF_PATH"
if [ ! -f "$IDF_PATH/export.sh" ]; then
  mkdir -p "$(dirname "$IDF_PATH")"
  git clone --branch "$IDF_VERSION" --depth 1 --recursive --shallow-submodules https://github.com/espressif/esp-idf.git "$IDF_PATH"
fi
if ! bash -c '. "$IDF_PATH/export.sh"' >/dev/null 2>&1; then
  "$IDF_PATH/install.sh" esp32s3
fi

if [ "${1:-}" = --cad ]; then
  echo "CAD packages"
  python3.12 -m venv hardware/cad/.venv
  hardware/cad/.venv/bin/python -m pip install --quiet --requirement hardware/cad/src/requirements.txt
fi

if [ "$(uname -s)" = Linux ] && ! id -nG | grep -qw dialout; then
  echo "To use the USB port: sudo usermod -aG dialout $USER, then log in again."
fi
echo "Done. Next: docs/guide.md, part 5"
