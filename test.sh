#!/usr/bin/env bash
# Runs all tests: the core library on this computer, then the ROS 2 packages in Docker.
# Usage: ./test.sh          everything (the ROS part is skipped if Docker is not running)
#        ./test.sh --core   only the core library
source "$(dirname "$0")/tools/setup.sh"

echo "== Core library =="
build_core
"$VENV/bin/ctest" --test-dir "$BUILD" --output-on-failure
if [ "${1:-}" = "--core" ]; then exit 0; fi

echo "== ROS 2 packages =="
if ! docker info > /dev/null 2>&1; then
  echo "SKIPPED: Docker is not running, so the ROS 2 packages were NOT tested."
  exit 0
fi
docker build -f "$ROOT/docker/Dockerfile" -t robot-navigation "$ROOT"
docker run --rm robot-navigation bash -c \
  'colcon test --packages-select robot_nav_ros --event-handlers console_cohesion+ && colcon test-result --verbose'
