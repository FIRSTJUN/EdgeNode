#!/usr/bin/env bash
set -euo pipefail

cd /workspace
export PYTHONPATH=/tmp/edgenode_morai_grpc:/tmp

exec 9>/tmp/kcity_crosswalk_shuttle_static23.lock
if ! flock -n 9; then
  echo "kcity_crosswalk_shuttle_static23 is already running" >&2
  exit 1
fi

if [[ "${KCITY_SKIP_APPLY:-0}" != "1" ]]; then
  python3 local_data/scenarios/kcity_crosswalk_shuttle_static23/apply_scenario.py
fi
exec python3 -u local_data/scenarios/kcity_crosswalk_shuttle_static23/run_scenario.py
