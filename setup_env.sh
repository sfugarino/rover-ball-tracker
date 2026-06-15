#!/usr/bin/env bash
# setup_env.sh — Install the RealSense ROS2 wrapper and create a Python venv.
#
# Usage:
#   bash setup_env.sh [ROS_DISTRO]
#   bash setup_env.sh humble    # default
#   bash setup_env.sh iron
#   bash setup_env.sh jazzy
#
# Steps
# -----
# [1] apt-install the RealSense ROS2 wrapper (realsense2_camera) + librealsense2
# [2] Install the RealSense udev rules so the camera is accessible without root
# [3] Create a Python venv with --system-site-packages (inherits rclpy, cv_bridge,
#     mavros_msgs, and the freshly installed realsense2_camera Python libs)
# [4] pip-install pure-Python packages from requirements.txt
# [5] Install this package in editable mode

set -euo pipefail

ROS_DISTRO="${1:-humble}"
VENV_DIR="$(pwd)/.venv"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"

# ── Preflight checks ────────────────────────────────────────────────────────
if [[ ! -f "${ROS_SETUP}" ]]; then
    echo "[ERROR] ROS2 setup not found at ${ROS_SETUP}"
    echo "        Install ROS2 ${ROS_DISTRO} or pass the correct distro name."
    exit 1
fi

if ! command -v python3 &>/dev/null; then
    echo "[ERROR] python3 not found. Install python3 and try again."
    exit 1
fi

# ── [1] RealSense ROS2 wrapper via apt ──────────────────────────────────────
echo "[1/5] Installing RealSense ROS2 wrapper (realsense2_camera) ..."

# Add Intel RealSense apt repository if not already present
if ! apt-key list 2>/dev/null | grep -q "Intel"; then
    echo "      Adding Intel RealSense apt key..."
    sudo mkdir -p /etc/apt/keyrings
    curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp \
        | sudo tee /etc/apt/keyrings/librealsense.pgp > /dev/null
    echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] \
https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/librealsense.list > /dev/null
    sudo apt-get update -qq
fi

sudo apt-get install -y \
    librealsense2-dkms \
    librealsense2-utils \
    "ros-${ROS_DISTRO}-realsense2-camera" \
    "ros-${ROS_DISTRO}-realsense2-description"

# ── [2] udev rules ──────────────────────────────────────────────────────────
echo "[2/5] Installing RealSense udev rules ..."
# librealsense2-dkms ships the rules; reload to activate without reboot
sudo udevadm control --reload-rules
sudo udevadm trigger
# Add current user to plugdev so they can access the camera
if ! groups | grep -q plugdev; then
    sudo usermod -aG plugdev "$USER"
    echo "      Added ${USER} to plugdev. Log out and back in for this to take effect."
fi

# ── [3] Create virtual environment ──────────────────────────────────────────
echo "[3/5] Creating virtual environment at ${VENV_DIR} ..."
python3 -m venv --system-site-packages "${VENV_DIR}"

# ── [4] Activate and install pip packages ───────────────────────────────────
echo "[4/5] Installing Python packages from requirements.txt ..."
# shellcheck disable=SC1091
source "${VENV_DIR}/bin/activate"
pip install --upgrade pip setuptools wheel --quiet
pip install -r requirements.txt

# ── [5] Install this package in editable mode ───────────────────────────────
echo "[5/5] Installing rover_ball_tracker in editable mode ..."
pip install -e . --quiet

# ── Activation instructions ──────────────────────────────────────────────────
echo ""
echo "══════════════════════════════════════════════════════════"
echo " Environment ready."
echo ""
echo " Source these in every new shell:"
echo "   source /opt/ros/${ROS_DISTRO}/setup.bash"
echo "   source ${VENV_DIR}/bin/activate"
echo ""
echo " Build and launch:"
echo "   cd ~/ros2_ws"
echo "   colcon build --packages-select rover_ball_tracker"
echo "   source install/setup.bash"
echo "   ros2 launch rover_ball_tracker ball_tracker.launch.py"
echo ""
echo " Start the RealSense camera separately:"
echo "   ros2 launch realsense2_camera rs_launch.py \\"
echo "     align_depth.enable:=true \\"
echo "     pointcloud.enable:=true"
echo "══════════════════════════════════════════════════════════"
