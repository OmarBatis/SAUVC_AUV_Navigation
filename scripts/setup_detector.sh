#!/usr/bin/env bash
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
# No ROS, simulator, world, or controller packages are installed or replaced here.
python3 -m venv --system-site-packages "$task_root/.venv"
"$task_root/.venv/bin/python" -m pip install --upgrade pip
"$task_root/.venv/bin/python" -m pip install \
  torch==2.6.0 torchvision==0.21.0 --index-url https://download.pytorch.org/whl/cpu
"$task_root/.venv/bin/python" -m pip install -r "$task_root/requirements_detector.txt"
echo "Detector dependencies installed. Run: bash scripts/build_original.sh"
