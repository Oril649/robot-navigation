#!/usr/bin/env bash
# Runs the ROS 2 version of the demo in Docker, without a window.
# Usage: ./ros_demo.sh [seed]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
docker build -f "$ROOT/docker/Dockerfile" -t robot-navigation "$ROOT"
docker run --rm robot-navigation ros2 launch robot_nav_ros navigation.launch.py \
  seed:="${1:-12}" exit_when_done:=true
