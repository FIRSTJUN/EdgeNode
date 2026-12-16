#!/usr/bin/env bash
set -euo pipefail

cd /workspace
pid_file=/tmp/kcity_crosswalk_shuttle_static23.controllers

if [[ ! -f "$pid_file" ]]; then
  echo "saved scenario controllers are not running"
  exit 0
fi

while read -r pid expected_ticks expected_script; do
  [[ -n "$pid" ]] || continue
  stat_file="/proc/$pid/stat"
  cmd_file="/proc/$pid/cmdline"
  if [[ ! -r "$stat_file" || ! -r "$cmd_file" ]]; then
    continue
  fi
  actual_ticks=$(awk '{print $22}' "$stat_file")
  actual_cmd=$(tr '\0' ' ' < "$cmd_file")
  if [[ "$actual_ticks" != "$expected_ticks" ||
        "$actual_cmd" != *"$expected_script"* ]]; then
    echo "refusing PID $pid: ownership changed" >&2
    exit 1
  fi
  kill -TERM "$pid"
  echo "stopped $expected_script pid=$pid"
done < "$pid_file"
