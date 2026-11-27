#!/usr/bin/env bash
# Advanced simulation, profile 'full_tasks'. Extra launch arguments are passed through, e.g.
#   bash scripts/run_full_tasks.sh seed:=7 headless:=true
set -euo pipefail
exec bash "$(cd -- "$(dirname -- "$0")" && pwd)/run_autonomy.sh" profile:=full_tasks "$@"
