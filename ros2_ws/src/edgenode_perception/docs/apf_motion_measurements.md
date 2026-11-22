# Measured static-obstacle qualification for first-stage APF

Current result: tracking/visibility/evidence implementation updated; actual MORAI
avoidance driving is NOT approved or demonstrated. No camera or adjacent-lane feature
was added. Existing Planning, APF/Frenet, Control Pure Pursuit/PID, watchdog and single
/ctrl_cmd owner remain. Existing live Bringup was not restarted or enabled.

## What changed

- Each cloud uses bracketing odometry interpolated to its acquisition stamp, including
  yaw wrap. No nearest/latest-pose fallback. Exact-stamp normalized LiDAR TF remains.
- Per-scan map transformation compensates ego translation and rotation. The tracker
  reports both changing base-frame relative velocity and compensated map velocity.
- Global one-to-one assignment replaces greedy nearest-neighbor updates. Alternative
  matches within .25 m, shape changes and >.25 s gaps reset confidence/history.
  Lost tracks remain UNKNOWN and cannot be promoted into stationary objects.
- Up to 60 observations are retained. At least one second and six observations,
  stable shape/association, fitted motion and an upper speed bound <=.05 m/s are
  required. The speed bound includes regression residual, historical position error
  and reference-validated velocity error. This is a bounded stationary hypothesis,
  not exact zero velocity. The planner still inflates drift over the full maneuver.
- STATIC_CANDIDATE without reference data is different from STATIC_VERIFIED.
  Moving/uncertain/unobserved objects cannot approve a path. Missing qualification
  no longer creates a false NONSTATIC or hash-mismatch error through infinite bounds.
- Records include observed size, radius, range, surface-distance lower bound where
  qualified, position/size uncertainty, motion interval and association reason.
  Observed extents are not silently treated as complete physical object dimensions.
- Range/yaw/ego-pose error bounds come from independent reference measurements.
  The distortion allowance also includes ego motion during the independently validated scan
  acquisition duration, scaled conservatively if the measured scan period grows. No per-point timestamps exist in the
  currently observed XYZ/intensity cloud; full per-point deskew is NOT claimed.
- Actual LiDAR origin is used for shadows, including before qualification. Each
  support cell's four corners are clipped by registered sensor-frame horizontal and
  vertical FOV, minimum range and measured maximum effective range. Gaps and shadow
  regions remain unknown. Sensor scan cadence is compared to recorded settings.
- Generic obstacle extraction covers the same qualified range as the visibility
  model; the old implicit 45 m object-extraction cutoff cannot hide an object inside
  a longer qualified path. Defaults for existing person-fusion callers remain 45 m.
- Only the measured actual vehicle body can be exempted as self occupancy. The
  conservative safety margin outside that body is NOT presumed observed/free.

## Actual observations and what they do not prove

Artifacts: local_data/apf_motion_validation/ in the workspace.

- before.json: original live status. Several fitted speeds were near 0 while the
  absent certificate caused NONSTATIC through an infinite error bound. Two nearby
  small clusters also exchanged ambiguous associations.
- real_sensor_tracking.json: read-only processing of actual clouds with the new
  tracker. 65 scans in ~7 seconds; 28,800 points/scan. Four clusters were stationary
  candidates, two ambiguous clusters stayed UNKNOWN. These are candidate returns,
  including large low structures, not independently labelled target identities.
  Five startup exact-TF buffer extrapolation retries were recorded; no latest TF was
  substituted. The ego was effectively stationary during this observation. Moving
  ego/turning compensation and moving-target rejection were tested synthetically,
  not proven by this real capture.
- morai_sensor_original.json and morai_settings_snapshot.json preserve the actual
  saved SensorInfo_2020_Hyundai_Sonata.json and its hash. The saved mount is
  (1.190,0,1.110), rotation zero, period ~.10000000149 s, /lidar/points frame /lidar.
  Actual exact TF was (1.190000057,0,1.110000014). The filename is a vehicle-name
  hint, NOT proof of active vehicle identity or dimensions. Saved model_type_id=0
  is not mapped to an invented FOV/range. The saved file contains neither those
  optical limits nor a vehicle dimension/braking specification.
- coverage_audit.json: current live original path did not have full support.
  286 support cells, first missing .5 m cell [-8,-5], i.e. base-frame
  x=[-4,-3.5], y=[-2.5,-2] m, in the tracking-error-expanded swept-body check.
  This capture predates the new runtime restart and is diagnostic measured support,
  not qualified visibility. A certificate cannot fill that cell. Real near-field
  coverage, sensor geometry or another reviewed observation mechanism is required.

No new /ctrl_cmd or operational occupancy publisher was started for these read-only
captures. No vehicle motion or braking trial was commanded. No independent target
position/size labels or active vehicle/body-origin confirmation were found.

## Shared schema-2 evidence

Bringup now passes the SAME default path to both occupancy and Provider:
/workspace/local_data/apf_simple/reviewed_evidence.json
Custom simple_evidence_path remains supported and is shared by both nodes.
The source file path/hash is exposed as simple_evidence_identity in both statuses,
including missing/unreadable states. The approved hash must match for motion.

Schema 1 or handwritten status flags cannot approve the new contract. The loader:
1. verifies every source/configuration artifact SHA256;
2. checks reference sample counts, units, limits, vehicle/base_link envelope, rigid
   TF, sensor FOV/range/cadence, finite error bounds and measurement time window;
3. recomputes the certificate from its original measurement session and rejects any
   hand-edited deceleration, uncertainty, approval metric or validity timestamp;
4. binds the measurement implementation source hashes as well;
5. rechecks artifact/config integrity and expiry at runtime. Failed regeneration
   produces a BLOCKED report that revokes an earlier bundle without deleting it.

Validity starts at generation time but expires no later than the OLDEST measurement
plus the reviewed valid_for_s window. New timer publications never renew it.
The reviewed motion scope is limited to the measured ego speed/yaw-rate range and the slowest tested brake-onset speed; runtime motion outside that scope is blocked.
The review window is an explicit controlled-scene/configuration scope; this is not
an estimate that a sensor will remain reliable for that duration. Current live data
is still checked every cycle. Changed sources require deliberate requalification
and a fresh Bringup session; STOP never auto-resets.

## Generate from real measurements, not flags

After building, inside Dev Container:

```bash
source /workspace/ros2_ws/install/setup.bash
ros2 run edgenode_perception apf_build_evidence \
  --session /workspace/local_data/apf_measurements/session.json
```

Output defaults to the shared path above. Optional --output selects another path,
which must also be passed to Bringup via simple_evidence_path. Missing/failed inputs
create only a .report.json, return exit code 2 and never generate an approved file.
The current incomplete actual session was run: BLOCKED, no approved file created.
Report: local_data/apf_simple/reviewed_evidence.json.report.json.

session.json must declare REAL_RECORDED provenance, reviewer, independent
reference_source, five input paths and explicit acceptance limits. All source paths
are relative to the session (or absolute /workspace paths). Do not label predictions
from this same algorithm as independent ground truth. MORAI object/ego truth may be
used OFFLINE to validate measurements; it is not an online APF obstacle input.

Required input files:

| Input | Required real recording |
|---|---|
| settings | Active vehicle ID, length/width/height/wheelbase; base_link front/rear/left/right/top/bottom extents; actual LiDAR frame/rigid transform/FOV/min range/scan period and acquisition duration. Original configuration_artifacts with hashes. At least 10 dimension and 10 body-extent comparisons against independent references. |
| registration | At least 10 paired observed_base_xyz_m/reference_base_xyz_m, ego observed/reference XY and yaw, common stamp_s and trial_id. Reference trajectories must include stationary, translating and turning ego cases; stationary-only evidence is rejected. Covers range, localization and transform errors. |
| distance_velocity | At least 10 paired object map positions, velocities and full sizes, classified_static and visibility_case. Both static and moving targets and fully_visible/partially_occluded cases are required. Any moving target classified static rejects qualification. Three prediction_trials with >=10 timestamped observed/reference positions each; reference motion must remain stationary. |
| visibility | At least 10 independently labelled cells: case visible/occluded/outside_fov/beyond_range, algorithm_observed, reference_observed, sensor_range_m, stamp_s. Any false clear rejects approval. Effective range is capped at the furthest independently supported visible measurement. Include low/small targets, partial occlusion and return-path geometry during actual review. |
| braking | At least three controlled low-speed full-stop trials, >=10 samples each: stamp_s, actual speed_mps, existing brake command. Speed at brake onset .5..3/3.6 m/s, brake >=.8 sustained to <=.05 m/s. Latency includes sampling interval; deceleration uses .8 times the slowest valid measured braking segment. Stop distance is integrated and compared to the reviewed available-distance limit. |

Every input also declares REAL_RECORDED provenance and reference_source. The exact
machine-readable fields and a complete SYNTHETIC-only fixture are in
apf_measurement_evidence.py and test/test_apf_measurement_evidence.py. Those test
fixtures are not deployed and must not be used to unlock MORAI.

Acceptance keys: vehicle_dimension_error_m, registration_error_m, position_error_m,
velocity_error_mps, size_error_m, max_stop_distance_m, controlled_prediction_horizon_s,
valid_for_s. Limits must be chosen/reviewed for the actual scene and references.
Position/size/velocity bounds use twice observed maximum reference errors (positive
numerical floors); prediction growth is also derived from actual static prediction
trials. Prediction horizon cannot exceed their shortest recorded duration, even if
acceptance requests a larger value. These are empirical scoped bounds, not universal
safety guarantees outside the recorded scene/sensor/target conditions.

Example row definitions:
- dimensions: observed_m/reference_m=[length,width,wheelbase]; extent rows use
  [front,rear,left,right] in base_link, stamp_s.
- prediction_trials[].samples: stamp_s, observed_map_xy_m, reference_map_xy_m.
- braking.trials[].samples: stamp_s, speed_mps, brake.
The existing control collision envelope stays half-length=2.9, half-width=1.4,
wheelbase=2.84. A real vehicle outside that envelope or with a different wheelbase
is rejected; its overall length alone is insufficient to validate body-origin placement.

## Remaining MORAI work and execution

1. Confirm the saved sensor profile is the active vehicle's configuration; export
   the actual vehicle dimensions/body origin and full LiDAR model parameters.
2. Perform independently referenced stationary/moving target trials including ego
   translation and turns. Measure distance, size, pose/registration and velocity
   errors at near/far ranges, including partially hidden targets.
3. Label near-field gaps and both outbound/return visibility. The observed missing
   cell above is a concrete current blocker. Increase actual observation coverage
   or change the controlled test setup; never relabel unknown cells as free.
4. Conduct the repeated brake=.8 low-speed physical simulator stops and verify
   measured stopping distance. No such trial was performed in this task.
5. Generate/review the scoped bundle; restart existing Bringup disarmed, inspect
   fresh readiness and only then explicitly request drive for low-speed acceptance.

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select edgenode_perception edgenode_bringup
source install/setup.bash
ros2 launch edgenode_bringup autonomy.launch.py planning_mode:=apf
```

Append start_localization:=false if retaining Localization. Stop the owning old
Bringup before restarting; no duplicate operational nodes. No live driving success
is claimed until obstacle-triggered braking, approved avoidance and return are
actually measured in MORAI.

Vehicle settings must also supply height_m, top_extent_m and bottom_extent_m in base_link; height consistency is checked, and obstacle extraction includes the validated body height plus margin.

## Validation and modified source files

Final regression: 912 passed, 4 skipped, plus 379 subtests. Includes ego translating
and rotating with a static target, a genuinely moving target, ambiguous association,
interpolated yaw wrap, FOV/range clipping, actual self-body exemption, farther object
extraction, manifest derivation/tamper/expiry/revocation and existing APF/Planning/
Control/Bringup regressions. These automatic scenarios use synthetic references.
Perception and Bringup builds passed. Installed APF Bringup in ROS_DOMAIN_ID=98
showed one expected owner for each final path/speed/ctrl_cmd/occupancy topic, the same
evidence descriptor in occupancy and Provider, target zero and brake=.8. Missing
inputs did not produce a false qualification-hash mismatch. Artifacts:
local_data/apf_motion_validation/bringup_isolated.json and .log.
This is separate from real sensor observation and is NOT actual driving validation.

Known earlier limitation remains: Control SIGINT cleanup could publish after context
shutdown. No Control source was changed here and no termination-time brake guarantee
is claimed. Normal running STOP output and physical braking/shutdown validation are
different checks; actual driving approval still requires resolving that lifecycle issue.

Changed files under ros2_ws/src:
- edgenode_perception/edgenode_perception/occupancy_tracking.py (new)
- edgenode_perception/edgenode_perception/lidar_visibility.py (new)
- edgenode_perception/edgenode_perception/apf_measurement_evidence.py (new)
- edgenode_perception/edgenode_perception/lane_occupancy.py
- edgenode_perception/edgenode_perception/lane_occupancy_node.py
- edgenode_perception/edgenode_perception/pedestrian_logic.py (optional cluster limits; legacy defaults retained)
- edgenode_perception/edgenode_perception/apf_simple_evidence.py
- edgenode_perception/edgenode_perception/apf_simple_policy.py
- edgenode_perception/edgenode_perception/apf_planning_provider_node.py
- edgenode_perception/setup.py
- edgenode_perception/config/apf_simple_evidence.example.json
- edgenode_bringup/launch/autonomy.launch.py (shared default evidence path)
- edgenode_perception/test/test_occupancy_tracking.py (new)
- edgenode_perception/test/test_apf_measurement_evidence.py (new)
- edgenode_perception/test/test_apf_simple_evidence.py
- edgenode_perception/test/test_apf_simple_policy.py
- edgenode_perception/docs/apf_motion_measurements.md (new)
- edgenode_perception/docs/apf_simple.md
