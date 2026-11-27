#!/usr/bin/env bash
# Advanced simulation, profile 'qualification'. Extra launch arguments are passed through, e.g.
#   bash scripts/run_qualification.sh seed:=7 headless:=true
set -euo pipefail
exec bash "$(cd -- "$(dirname -- "$0")" && pwd)/run_autonomy.sh" profile:=qualification "$@"
