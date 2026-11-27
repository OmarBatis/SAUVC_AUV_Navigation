#!/usr/bin/env bash
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
cd "$task_root"
task_python=python3
if [[ -x "$task_root/.venv/bin/python" ]]; then task_python="$task_root/.venv/bin/python"; fi
# ROS 2 provides the xacro module (robot model checks); not needed for the other tests.
if [[ -f /opt/ros/humble/setup.bash ]]; then set +u; source /opt/ros/humble/setup.bash; set -u; fi
"$task_python" -m unittest discover -s tests_autonomy -v
"$task_python" -m unittest discover -s detector_update_tests -v
"$task_python" scripts/check_autonomy.py
if command -v make >/dev/null && command -v gcc >/dev/null; then make -C firmware test; else echo "gcc/make missing: firmware host tests skipped"; fi
