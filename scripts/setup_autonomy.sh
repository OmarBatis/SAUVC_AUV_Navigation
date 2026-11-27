#!/usr/bin/env bash
# One-time dependency setup for the advanced SAUVC stack on Ubuntu 22.04 (WSL2),
# ROS 2 Humble and Gazebo Harmonic. ROS and Gazebo themselves are NOT installed
# or replaced here: the original simulator already runs on your machine.
#   bash scripts/setup_autonomy.sh            # standard setup
#   bash scripts/setup_autonomy.sh --openvins # + optional OpenVINS build deps
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble must already be installed (/opt/ros/humble/setup.bash not found)."; exit 1
fi
if ! command -v gz >/dev/null 2>&1; then
  echo "Gazebo Harmonic ('gz') not found. Install it as for the original simulator first."; exit 1
fi
gz_version="$(gz sim --versions 2>/dev/null | head -n1 || true)"
case "$gz_version" in
  8.*) echo "Gazebo Sim $gz_version (Harmonic) found." ;;
  *) echo "WARNING: 'gz sim --versions' reports '$gz_version'; this project targets Gazebo Harmonic (gz-sim 8)." ;;
esac

sudo apt-get update
# ROS build/runtime packages used by the advanced stack.
sudo apt-get install -y python3-venv python3-colcon-common-extensions python3-yaml \
  ros-humble-rosidl-default-generators ros-humble-visualization-msgs ros-humble-vision-msgs \
  ros-humble-cv-bridge ros-humble-tf2-ros ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui
# Gazebo Harmonic development headers for the custom systems in src/auv_gz_plugins
# (ball hydrodynamics, engagement-gated gripper, world monitor, joint-state rate).
# These come from the OSRF apt repository that provided Gazebo Harmonic.
sudo apt-get install -y libgz-sim8-dev libgz-plugin2-dev libgz-transport13-dev libgz-msgs10-dev || {
  echo "Could not install the gz-sim 8 development packages."
  echo "Add the OSRF repository (https://gazebosim.org/docs/harmonic/install_ubuntu) and re-run."; exit 1; }
# Optional pure-Python bridge (bridge:=python) used when ros_gz_bridge is unavailable.
sudo apt-get install -y python3-gz-transport13 python3-gz-msgs10 || \
  echo "NOTE: python3-gz-transport13/python3-gz-msgs10 not installed; use the default bridge:=ros_gz."

set +u; source /opt/ros/humble/setup.bash; set -u
if ! ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1; then
  echo "WARNING: ros_gz_bridge not found. For Harmonic on Humble install: sudo apt install ros-humble-ros-gzharmonic"
  echo "         (or run with bridge:=python)."
fi

if [[ "${1:-}" == "--openvins" ]]; then
  sudo apt-get install -y libeigen3-dev libboost-all-dev libceres-dev libopencv-contrib-dev
fi
bash "$task_root/scripts/setup_detector.sh"
"$task_root/.venv/bin/python" -m pip install -r "$task_root/requirements_autonomy.txt"
echo "Dependencies installed. Next: bash scripts/build_autonomy.sh"
