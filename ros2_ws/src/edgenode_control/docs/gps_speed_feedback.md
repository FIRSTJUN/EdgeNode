# GPS speed feedback for the first K-City test

Control accepts `/localization/gps_speed` (`std_msgs/msg/Float32`, m/s).
The selected measurement is converted to km/h for the existing speed PID and
speed-dependent lookahead. Steering, PID gains, signs and pedal limits are unchanged.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `speed_source` | `gps` | `gps`, `ego_status`, or `auto`; unknown modes safe-stop |
| `gps_speed_topic` | `/localization/gps_speed` | Scalar measured speed in m/s |
| `gps_speed_max_mps` | `15.0` | Inclusive physical validity gate, matching current Localization |
| `gps_speed_timeout_sec` | `0.6` | GPS expires at age >= timeout |
| `status_timeout_sec` | `0.6` | Legacy Ego status freshness; original inclusive boundary retained |

The physical GPS gate is **not a commanded-speed limit**. Zero is valid.
NaN, infinity, negative or over-limit GPS speeds invalidate GPS immediately and
never refresh its last-valid receive timestamp. An invalid physical limit also
fails closed. Ego velocity keeps its existing XYZ magnitude conversion; nonfinite
Ego measurements invalidate that source without refreshing its timestamp.

`gps` never falls back to Ego status. `ego_status` never falls back to GPS.
`auto` chooses the newest valid, nonexpired receive timestamp. Equal timestamps
keep the active source, or choose GPS if no source is active. Repeated arrival
of newer sources can switch the selection; every actual source transition resets
the speed PID before its next update. Missing/expired sources cannot be reused.
No eligible source clears the selected speed, invokes the existing safe stop and
resets PID. Recovery starts with fresh PID state. Command, path and localization
watchdogs remain required in every mode. Invalid poses/paths still safe-stop.

Freshness uses ROS receive time because Float32 carries no acquisition timestamp.
This detects stopped callbacks, not upstream measurement age or replayed messages.
With a 30 Hz loop, expiry is acted on at the first control tick at/after 0.6 s.
Keep the existing live ROS clock policy during the simulator test.

## Offline validation (no vehicle commands)

All Control test publishers, subscriptions and timers are mocked. These tests do
not create a ROS node or publish `/ctrl_cmd`. Disable external pytest plugin
autoload to avoid the image's launch_testing/pytest version conflict.

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 \
  python3 -m pytest -q -p no:cacheprovider src/edgenode_control/test
```

Build the updated Control package before restarting its existing launch process:

```bash
colcon build --symlink-install --packages-select edgenode_control
source install/setup.bash
```

A running Control must be restarted to add the new subscription and parameters.
Do not start a second Control alongside the old one. This change does not restart
nodes, alter Planning or enable driving.

## Preparation for a target speed no greater than 5 km/h

Current Planning YAML has `enable_drive: false` but `max_drive_speed_kmh: 50.0`.
Planning already clamps its requested target to
`min(recommended_speed, max_drive_speed_kmh)` and applies its readiness/FSM gates.
For a later approved test, set the existing `max_drive_speed_kmh` to 5.0 or lower
while driving is disabled, then read back the value. Commands below are preparation
instructions only; they are not executed by this change and do not enable driving.

```bash
ros2 param get /planning_node enable_drive
# Continue only if false; otherwise disable driving before any preparation.
ros2 param set /planning_node max_drive_speed_kmh 5.0
ros2 param get /planning_node max_drive_speed_kmh
ros2 param get /planning_node enable_drive
ros2 param get /control_node speed_source
ros2 param get /control_node gps_speed_timeout_sec
ros2 topic info /ctrl_cmd --verbose
```

Set/verify the cap after any Planning restart because runtime overrides are not
persisted. Do not use a manual target publisher to bypass Planning. This caps the
requested speed, not a guaranteed instantaneous vehicle speed: PID overshoot,
GPS delay/noise and stopping distance require observation. Use a straight route,
check localization/path freshness and GPS rate (~5 Hz), confirm a single Control
publisher, MORAI external-control mode and an available emergency stop before a
separately authorized drive. Keep `enable_drive=false` throughout this preparation.
