# Usage: source env.sh  (works from bash and zsh)
export MICROMANIPULATOR_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]:-${(%):-%x}}")" && pwd)"
export MICROMANIPULATOR_PYTHON="$MICROMANIPULATOR_ROOT/.venv/bin/python"
export MICROMANIPULATOR_PORT="${MICROMANIPULATOR_PORT:-$(ls /dev/cu.usbmodem* /dev/ttyACM* 2>/dev/null | head -1)}"
export IDF_PATH="${IDF_PATH:-$HOME/esp/esp-idf-v5.5}"
