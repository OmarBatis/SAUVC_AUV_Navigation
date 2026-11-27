#!/usr/bin/env bash
# Record a complete advanced-stack run with rosbag2 (run in a second terminal).
#   bash scripts/record_autonomy.sh            # all non-image topics + camera_info
#   bash scripts/record_autonomy.sh --images   # also raw camera images (large)
# For a compact JSONL record (used by the mission runner) see scripts/mission_recorder.py.
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "Use your existing ROS 2 Humble / Gazebo Harmonic environment."
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$task_root/.venv/bin/activate" ]]; then source "$task_root/.venv/bin/activate"; fi
source "$task_root/install/setup.bash"
set -u
cd "$task_root"
topics=(
  /clock /imu/data /depth_sensor /sensors/altitude /sensors/bottom_points /sensors/obstacle_scan
  /front_camera/camera_info /back_camera/camera_info /down_camera/camera_info /up_camera/camera_info
  /joint_states /claw/presence /claw/extend_cmd /claw/finger_cmd
  /acoustics/bearing /acoustics/estimate /acoustics/association
  /comms/modem_rx /comms/status /mission/flare_order
  /localization/odom /localization/valid /localization/status /localization/path /localization/revision
  /perception/tracked_targets /perception/relative_targets /perception/landmark_measurements
  /perception/overhead_drums /perception/balls /perception/mat /perception/surfacing_square
  /perception/gate_sonar_status /perception/colours /perception/heartbeat /perception/markers
  /mapping/occupancy /planner/status /planner/events /planner/path
  /mission/status /mission/fsm /mission/estop /manipulator/goal /manipulator/state
  /cmd_vel /cmd_depth /cmd_vel_ramped /control/status
  # simulation-only (evaluation records; absent on the vehicle)
  /evaluation/localization /evaluation/score /evaluation/events /sim/referee/events /sim/comms_log /ground_truth
)
if [[ "${1:-}" == "--images" ]]; then
  topics+=(/front_camera/image_raw /back_camera/image_raw /down_camera/image_raw /up_camera/image_raw)
fi
exec ros2 bag record -o "sauvc_run_$(date +%Y%m%d_%H%M%S)" "${topics[@]}"
