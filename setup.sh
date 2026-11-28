#!/bin/bash
set -e

sudo apt update
sudo apt install -y \
    ros-jazzy-ros-gz \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-robot-localization \
    ros-jazzy-rtabmap-ros \
    ros-jazzy-rviz2 \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-xacro \
    ros-jazzy-rosbag2 \
    python3-numpy \
    python3-pil \
    git

mkdir -p src terrain worlds models scripts config launch data results

find scripts -name "*.sh" -exec chmod +x {} +

echo "Setup complete!"
