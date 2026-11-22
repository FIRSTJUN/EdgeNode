# K-City path tracking diagnosis and offline validation

## Scope and evidence

Read-only subscriptions observed the current MORAI stream for 8 seconds. No vehicle
commands were published by the audit and no running node, parameter, simulator,
map/model data or Docker configuration was changed. Planning enable_drive was
false, max_drive_speed_kmh was 5.0, Control speed_source was gps, and the live
steering_sign was **+1.0**. The checked-in Control YAML still specifies **-1.0**.
A restart can therefore change the effective sign; do not assume either is verified.

Current stream differs from the reported earlier run: EgoVehicleStatus now has
one publisher and delivered 399 samples, GPS 40, IMU 392, EKF Odometry 394.
Planning reported MAP_MATCH_LOST / WAIT_FOR_MAP_MATCH and target speed zero.
Observed CtrlCmd was accel=0, brake=0.8, front_steer=0. This audit is of a stopped
vehicle after the incident, not a reproduction of the incident.

### Coordinates and heading

- GPS EPSG:4326 -> EPSG:32652 with always_xy=True; subtract offsets
  (302459.942, 4122635.537). This equals the MGeo global_info origin and CRS.
- Latest GPS local XY: (30.153488, 1120.821043) m.
- EKF XY: (30.153573, 1120.821122) m.
- Ego ground-truth XY: (30.128693, 1120.830444) m; latest-sample discrepancy
  0.02657 m. These are close asynchronous stationary samples, not a full-map survey.
- EKF ENU yaw: 37.519910 degrees; Ego heading: 37.519924 degrees.
  Difference 0.0000143 degrees. The current pose is **not 180 degrees reversed**.
- IMU quaternion has negative z and w; q and -q encode the same orientation.
  Its sign must not be mistaken for a heading reversal.
- Nearest MGeo link is A219BS010380 at 4.12668 m, heading 61.00847 degrees,
  heading difference 23.48856 degrees. It fails the existing 4 m match-distance gate.
- Previously reported A219BS010404 is now 171.464 m away. No automatic pose reset
  or map offset adjustment is justified by this stopped snapshot.

Planning publishes local/global Path whenever map matching, directed routing and
local extraction succeed; enable_drive=false only gates motion. Thus the current
missing Paths are explained by match loss, not drive disabling. Control publishes
path_error only after valid inputs and a successful Pure Pursuit result, so missing
path_error alone cannot diagnose a ROS transport failure.

### Sensor timing and speed

GPS header dt min/median/max = 0.160 / 0.203 / 0.223 s, no repeats/backwards stamps.
GPS speed was zero, in m/s; Control converts by 3.6. IMU header dt min/median/max
= 0 / 0.018 / 0.058 s; 48 repeated stamps and no backwards stamps were observed.
The old callback skipped prediction but re-fused the same quaternion and published
another Odometry. This gives duplicated evidence and can overstate certainty; it
is not evidence of a 180-degree yaw error. It now ignores duplicate/backward IMU
measurements without modifying the EKF, renewing freshness or emitting Odometry.

## Confirmed code defects repaired

1. Control accepted empty/mismatched Path and Odometry frames without any transform.
   It now requires control_frame_id=map and vehicle_frame_id=base_link, rejects
   conflicting per-pose frames, and normalizes a finite nonzero quaternion. Invalid
   data clears the usable pose/path and does not renew its receive watchdog.
2. Finite large tracking errors were diagnostic only. max_path_error_m=2.0 now
   gates driving using the existing nearest projection distance. This is a
   conservative test threshold, **not a measured lane/vehicle-clearance limit**.
3. A target in front did not establish that the ordered path points forwards.
   A vehicle past an endpoint facing backwards could receive a forward target on
   a reverse-direction route. Control now checks the nearest ordered segment
   tangent against yaw (max_path_heading_error_deg=80, matching the map heading
   gate). Pure Pursuit's existing behind-target rejection remains unchanged.
4. GPS loss/invalidity did not stop IMU-driven EKF Odometry; status remained READY
   after sensor loss. Localization now gates output on valid advancing GPS and
   IMU reception, using monotonic receive time with sensor_timeout_sec=0.6.
   Status becomes SENSORS_STALE and Odometry is suppressed. Existing Control GPS
   and pose watchdogs then stop/reset PID; Control does not depend on that status
   string. With GPS selected its own GPS dropout watchdog still expires at 0.6 s.
   In another speed mode, sensor gate plus pose watchdog can add up to approximately
   1.2 s plus scheduling. Invalid sensor flags suppress pose immediately, but a
   previously received Control pose can remain eligible until its watchdog expires.

The EKF state equations, Q/R, Dijkstra, MapMatcher, local progression, Pure Pursuit,
lookahead, steering conversion, speed PID gains and pedal limits were preserved.
GPS scalar speed still has no acquisition timestamp; receive freshness cannot
prove upstream age. Planning itself still retains its latest pose/cache on input
loss; Control's independent localization watchdog is the final stale-pose gate.
No epsilon/heading offset/steering-sign guess was introduced.

## Offline route experiment

`tools/control/offline_kcity_tracking.py` imports only ROS-independent algorithms,
loads map JSON read-only and contains no rclpy publisher. Start A219BS010404,
goal A119BS010245: 20 links / 652 points, endpoint-to-node and interlink gap both
0 m. Geometric XY length is 879.0366 m; Dijkstra metadata cost is 916.39 m.
These are different quantities, not opposite route direction.

At 5 km/h, 30 Hz and initial left offset 0.955 m, assuming right-positive MORAI
wire steering and sign=-1, the bicycle model reaches within 0.25 m of the route end
in 632.633 simulated seconds. Both left and right turn steps occur; max error
0.955 m, final error 0.0000315 m. Opposite wire polarity is stopped at 2.633 s,
error 2.009 m. A 180-degree heading mismatch fails immediately. A large initial
offset also fails; whole-route initial projection can choose a nearby later leg,
so this case is not proof that the original start link remains appropriate.

The simulation assumes a rear-axle pose, fixed speed, no slip, no steering delay
and the declared polarity. It does not model the PID/vehicle dynamics, GPS antenna
lever arm, road width, braking distance or actual MORAI front wheels. It terminates
near the endpoint rather than solving route-end deceleration. It therefore does
**not** establish stable real MORAI driving or the actual wire steering polarity.

The official protocol documents normalized front_steer in [-1,1] as desired angle
/ maximum wheel angle, and longlCmdType=1 for pedal control. It does not specify
the positive steering direction on the cited table:
https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ros-2
The installed ROS2 interface uses snake_case fields; no radians are sent directly.
The actual vehicle's wheelbase/max-wheel-angle/reference point still need checking.

## Reproduce without touching the live simulator

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws
ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider \
  src/edgenode_control/test src/edgenode_localization/test \
  src/edgenode_planning/test /workspace/tools/control/test_offline_tracking.py
python3 -B /workspace/tools/control/offline_kcity_tracking.py
```

Unit Control publishers are mocked. ROS transport tests use a separate domain and
remapped fixture topics. Test configuration never changes live Planning parameters.

## Before a separately authorized MORAI retest

- Keep enable_drive=false. Runtime currently has 5.0 km/h cap but YAML retains 50.0;
  runtime currently has steering_sign=+1 while YAML is -1. Read back after any restart.
- Rebuild Control and Localization and restart only during an approved stopped
  session. This change does not restart processes. Building alone does not reload
  their already imported Python code or declare their new parameters.
- Manually recover a known on-route pose; require MATCHED, a fresh local Path and
  a small path/yaw error before enabling. Never widen matching/error thresholds
  to disguise an off-road pose.
- Check wheel geometry and whether GPS/Ego pose is at the rear axle. Confirm the
  actual IMU mounting and ENU heading during movement, not only when stationary.
- Determine actuator polarity from logged command -> actual front-wheel angle ->
  gyro sign -> GPS travel bearing during a separately authorized controlled test.
  Do not infer it from changing steering_sign until a path happens to look better.
- Prefer <=1 km/h initially and <=5 km/h only after straight/left/right checks,
  with a short session lease, immediate manual stop and clear road. The 2 m error
  threshold must be reduced if lane clearance requires it. It is not a containment
  guarantee; braking distance and control latency remain.
- Record raw GPS/IMU, Ego status, EKF Odometry, both Paths, path index/progress,
  map-match heading/distance, all Control target/steering/error diagnostics, CtrlCmd,
  drive/FSM status and parameter events. Preserve runtime parameter dumps.

No incident bag was found in the repository logs/rosbags locations checked. The
historical root cause remains unproven without synchronized incident commands,
pose and route. Confirmed safety defects are repaired; stable real straight/left/
right tracking and post-change MORAI recovery remain unverified.
