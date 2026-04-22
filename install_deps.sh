#!/usr/bin/env bash
# Install Python dependencies for traffic_robot_sim
set -e

echo "==> Removing conflicting OpenCV packages..."
pip3 uninstall -y opencv-python 2>/dev/null || true

echo "==> Installing Python dependencies..."
pip3 install "numpy<2" tensorflow "opencv-python-headless<4.12" --break-system-packages 2>/dev/null || pip3 install "numpy<2" tensorflow "opencv-python-headless<4.12"

echo ""
echo "==> Installing ROS2 system packages..."
sudo apt-get update -qq
sudo apt-get install -y \
    ros-jazzy-ros-gz \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-cv-bridge \
    ros-jazzy-nav-msgs \
    python3-colcon-common-extensions 2>/dev/null || true

echo ""
echo "==> All dependencies installed."
