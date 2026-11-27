#!/usr/bin/env bash
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "Use the existing ROS 2 Humble environment for your working original project."
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$task_root/.venv/bin/activate" ]]; then
  source "$task_root/.venv/bin/activate"
fi
set -u
cd "$task_root"
set +u
source "$task_root/install/setup.bash"
set -u
if [[ ! -x "$task_root/install/auv_planar_sim/lib/auv_planar_sim/auv_6dof_controller.py" ]]; then
  echo "The original controller is missing or lacks execute permission."
  echo "Run: bash scripts/build_original.sh"
  exit 1
fi
exec ros2 launch auv_planar_sim simulation.launch.py "$@"
