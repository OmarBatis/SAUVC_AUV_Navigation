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
# ZIP extraction can discard execute bits. ament's symlink install keeps the
# source file permissions, so PROGRAMS alone does not make these nodes runnable.
chmod +x \
  "$task_root/src/simple_auv_simulation/auv_planar_sim/auv_6dof_controller.py" \
  "$task_root/src/simple_auv_simulation/auv_planar_sim/auv_teleop.py"
python3 -c 'import cv2, torch, ultralytics' || {
  echo "Detector dependencies missing. Run: bash scripts/setup_detector.sh"
  exit 1
}
python3 -c 'from colcon_core.command import main; raise SystemExit(main())' \
  build --symlink-install --cmake-force-configure \
  --packages-select object_detection auv_planar_sim auv_manager
for task_script in auv_6dof_controller.py auv_teleop.py; do
  task_installed="$task_root/install/auv_planar_sim/lib/auv_planar_sim/$task_script"
  if [[ ! -x "$task_installed" ]]; then
    echo "Build completed, but this installed node is missing or not executable: $task_installed"
    echo "Inspect its symlink target and the auv_planar_sim build output before launching."
    exit 1
  fi
done
echo "Original simulator executables are installed and runnable."
