#!/usr/bin/env bash
set -euo pipefail

cd /workspace
if [[ "${KCITY_DISABLE_OVERTAKE_VEHICLE:-0}" != 1 ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  set -u
fi
export PYTHONPATH=/tmp/edgenode_morai_grpc:/tmp${PYTHONPATH:+:$PYTHONPATH}

exec 9>/tmp/kcity_crosswalk_shuttle_static23.lock
if ! flock -n 9; then
  echo "kcity_crosswalk_shuttle_static23 is already running" >&2
  exit 1
fi

if [[ "${KCITY_SKIP_APPLY:-0}" != "1" ]]; then
  python3 local_data/scenarios/kcity_crosswalk_shuttle_static23/apply_scenario.py
fi

pid_file=/tmp/kcity_crosswalk_shuttle_static23.controllers
vehicle_pid=
pedestrian_pid=

cleanup() {
  trap - EXIT INT TERM
  for pid in "$vehicle_pid" "$pedestrian_pid"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid"
    fi
  done
  for pid in "$vehicle_pid" "$pedestrian_pid"; do
    if [[ -n "$pid" ]]; then
      wait "$pid" 2>/dev/null || true
    fi
  done
  rm -f "$pid_file"
}
trap cleanup EXIT INT TERM

python3 -u local_data/scenarios/kcity_crosswalk_shuttle_static23/run_vehicle_controller.py &
vehicle_pid=$!
python3 -u local_data/scenarios/kcity_crosswalk_shuttle_static23/run_pedestrian.py &
pedestrian_pid=$!

vehicle_ticks=$(awk '{print $22}' "/proc/$vehicle_pid/stat")
pedestrian_ticks=$(awk '{print $22}' "/proc/$pedestrian_pid/stat")
printf '%s %s %s\n%s %s %s\n' \
  "$vehicle_pid" "$vehicle_ticks" run_vehicle_controller.py \
  "$pedestrian_pid" "$pedestrian_ticks" run_pedestrian.py > "$pid_file"

# Waiting for one controller never terminates the other controller.
set +e
wait "$vehicle_pid"
vehicle_rc=$?
wait "$pedestrian_pid"
pedestrian_rc=$?
set -e
echo "vehicle_controller_exit=$vehicle_rc pedestrian_controller_exit=$pedestrian_rc"
