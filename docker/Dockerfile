# ROS 2 Jazzy without a desktop. Build from the project folder:
#   docker build -f docker/Dockerfile -t robot-navigation .
FROM ros:jazzy-ros-base

RUN apt-get update \
  && apt-get install -y --no-install-recommends libgtest-dev \
  && rm -rf /var/lib/apt/lists/*

# Keep ROS messages inside the container.
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

WORKDIR /ws
COPY robot_nav_core src/robot_nav_core
COPY robot_nav_ros src/robot_nav_ros

# One compiler at a time, so that it also builds on a small computer.
RUN . /opt/ros/jazzy/setup.sh \
  && MAKEFLAGS=-j1 colcon build --executor sequential --event-handlers console_direct+

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "robot_nav_ros", "navigation.launch.py", "exit_when_done:=true"]
