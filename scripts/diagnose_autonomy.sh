#!/usr/bin/env bash
set -euo pipefail
task_root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$task_root/.venv/bin/activate" ]]; then source "$task_root/.venv/bin/activate"; fi
source "$task_root/install/setup.bash"
set -u
cd "$task_root"
exec python "$task_root/scripts/diagnose_autonomy.py" "$@"
