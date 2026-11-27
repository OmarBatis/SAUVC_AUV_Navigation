#!/usr/bin/env bash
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
if [[ ! -f "$task_root/install/auv_bringup/share/auv_bringup/package.xml" ]]; then
  echo "This workspace is not built yet: bash scripts/build_autonomy.sh"
  exit 1
fi
if [[ ! -x "$task_root/install/auv_autonomy/lib/auv_autonomy/detection_viewer" ||
      ! -f "$task_root/install/xyz_octagon_1_line_assembly/share/xyz_octagon_1_line_assembly/meshes/sim/octagon_body.dae" ||
      ! -f "$task_root/install/auv_planar_sim/share/auv_planar_sim/models/sauvc_pool_2027/model.sdf" ]]; then
  echo "XYZ Octagon robot, SAUVC 2027 pool or detection viewer missing from this build. Run bash scripts/build_autonomy.sh."
  exit 1
fi
set +u
source "$task_root/install/setup.bash"     # sourced last: shadows packages of any older workspace
set -u
exec ros2 launch auv_bringup simulation.launch.py "$@"
