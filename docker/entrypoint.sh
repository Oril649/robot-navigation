#!/bin/bash
# Makes ROS 2 and this project available, then runs the given command.
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
