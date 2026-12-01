FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-pip python3-rosdep \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-moveit ros-jazzy-robot-state-publisher \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-xacro ros-jazzy-cv-bridge ros-jazzy-vision-msgs \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --break-system-packages nats-py pydantic PyYAML ultralytics
WORKDIR /workspace/ros2_ws

