# Shared by demo.sh and test.sh: makes sure CMake and Pillow exist (in .venv, nothing system-wide)
# and builds the core library.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="$ROOT/.venv"
BUILD="$ROOT/build/core"

if [ ! -f "$VENV/ready" ]; then
  echo "First run: installing CMake and Pillow into .venv ..."
  python3 -m venv "$VENV"
  "$VENV/bin/pip" install --quiet --disable-pip-version-check -r "$ROOT/tools/requirements.txt"
  touch "$VENV/ready"
fi

build_core() {
  "$VENV/bin/cmake" -S "$ROOT/robot_nav_core" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release > /dev/null
  "$VENV/bin/cmake" --build "$BUILD" --parallel "${JOBS:-2}"
}
