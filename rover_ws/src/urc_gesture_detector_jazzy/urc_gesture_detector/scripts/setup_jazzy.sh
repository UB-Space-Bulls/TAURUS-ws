#!/usr/bin/env bash
set -eo pipefail

pkg_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
workspace=$(cd "$pkg_dir/../.." && pwd)
if [[ "$pkg_dir" != "$workspace/src/"* ]]; then
    echo "Extract urc_gesture_detector directly under your ROS workspace's src folder." >&2
    exit 1
fi
source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 24.04 ]]; then
    echo "This installer targets Ubuntu 24.04 with the ROS 2 Jazzy apt repository configured." >&2
    exit 1
fi
venv="${URC_GESTURE_VENV:-$HOME/.venvs/urc-gesture-jazzy}"
apt=(apt-get)
if (( EUID != 0 )); then apt=(sudo apt-get); fi
"${apt[@]}" update
"${apt[@]}" install -y ros-jazzy-ros-base ros-jazzy-realsense2-camera \
    ros-jazzy-realsense2-description ros-jazzy-librealsense2 ros-jazzy-cv-bridge \
    ros-jazzy-message-filters ros-jazzy-rqt-image-view python3-colcon-common-extensions python3-venv
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -m venv --system-site-packages "$venv"
source "$venv/bin/activate"
python -m pip install --upgrade pip
if [[ "${URC_USE_EXISTING_TORCH:-0}" == 1 ]]; then
    python -c 'import torch, torchvision; print("Using existing PyTorch", torch.__version__)'
else
    python -m pip install --index-url https://download.pytorch.org/whl/cpu \
        'torch==2.7.1' 'torchvision==0.22.1'
fi
python -m pip install -r "$pkg_dir/requirements.txt"
python -c 'import cv2, cv_bridge, lap, message_filters, rclpy, torch, torchvision, ultralytics'
cd "$workspace"
python /usr/bin/colcon build --packages-select urc_gesture_detector
echo "Built the gesture detector in $workspace. Source install/setup.bash in your terminal."
