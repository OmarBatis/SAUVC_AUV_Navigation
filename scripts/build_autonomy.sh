#!/usr/bin/env bash
# Build the original packages plus the advanced stack (ROS 2 Humble, Gazebo Harmonic).
#   bash scripts/build_autonomy.sh            # standard build
#   bash scripts/build_autonomy.sh --openvins # + optional OpenVINS C++ estimator
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "Use your existing ROS 2 Humble / Gazebo Harmonic environment."
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$task_root/.venv/bin/activate" ]]; then source "$task_root/.venv/bin/activate"; fi
set -u
cd "$task_root"
# ZIP extraction can drop execute bits; ament symlink installs keep source permissions.
chmod +x src/simple_auv_simulation/auv_planar_sim/auv_6dof_controller.py \
  src/simple_auv_simulation/auv_planar_sim/auv_teleop.py scripts/*.sh scripts/*.py
python3 -c 'import cv2, torch, ultralytics, scipy, yaml' || {
  echo "Python dependencies missing. Run: bash scripts/setup_autonomy.sh"
  exit 1
}
task_packages=(auv_nav_msgs auv_gz_plugins object_detection auv_planar_sim auv_manager xyz_octagon_1_line_assembly auv_autonomy
               auv_hardware auv_bringup)
if [[ "${1:-}" == "--openvins" ]]; then task_packages+=(ov_core ov_init ov_msckf); fi
python3 -c 'from colcon_core.command import main; raise SystemExit(main())' \
  build --symlink-install --cmake-force-configure --packages-select "${task_packages[@]}" \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
for task_script in auv_6dof_controller.py auv_teleop.py; do
  if [[ ! -x "install/auv_planar_sim/lib/auv_planar_sim/$task_script" ]]; then
    echo "Installed simulator script missing/not executable: $task_script"; exit 1
  fi
done
for plugin in SauvcHydrodynamicBody SauvcCagingGripper SauvcWorldMonitor SauvcJointStateRate; do
  if [[ ! -f "install/auv_gz_plugins/lib/auv_gz_plugins/lib${plugin}.so" ]]; then
    echo "Gazebo system not built: lib${plugin}.so (see src/auv_gz_plugins/README.md)"; exit 1
  fi
done
set +u
source "$task_root/install/setup.bash"
set -u
python3 scripts/check_ros_runtime.py
echo "Built. Next: bash scripts/run_autonomy.sh   (see README.md for the profiles)"
