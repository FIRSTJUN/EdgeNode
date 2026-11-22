# APF live inputs: implementation and current qualification limits

Current mode mapping: `apf` / `apf_simple` now select first-stage LiDAR avoidance;
`apf_lane` preserves the earlier lane policy. See edgenode_perception/docs/apf_simple.md.

This is NOT a completed driving approval. Existing operational Bringup and Control
are used. No APF controller or command gate was added. Control source and gains
were not modified in this work. enable_drive remains false at startup.

## Reject reasons and exact contracts

The common checks are in edgenode_perception/lane_maneuver_shadow.py:gates
(lines 100 onward); APF Planning reuses them through DrivePolicy.gates. Inputs
arrive through LaneManeuverShadowNode.frame, inherited by APFPlanningProvider.

| Rejection | Input | Required check / actual issue |
|---|---|---|
| FUSION_RISK_UNVERIFIED | /perception/pedestrian_fusion_diagnostics | risk_valid and calibration_verified must be true; PedestrianFusionNode.enrich_diagnostics additionally requires artifact-backed calibration/distance/velocity/TTC reference checks. Live risk is UNKNOWN, calibration missing, braking unverified. |
| LANE_ID_OR_MAP_CAMERA_UNKNOWN | /localization/odometry, /perception/lane_geometry, MGeo, calibration/evidence files | LaneMapContext.resolve requires unambiguous map match, <=1 m residual and <=20 deg heading, reviewed map alignment and observed boundaries within .6 m of reviewed lane boundaries. No calibrated map-camera boundaries are available. |
| MAP_EVIDENCE_UNVERIFIED | evidence_path | Alignment evidence with actual map hash, nonempty evidence and valid_until_s >= ROS time, plus road/corridor/permission records. None approved. |
| MAP_VERSION_MISMATCH | map_dir/link_set.json vs evidence_path.map_hash | Exact SHA256 of link_set.json. Missing evidence hash is not a corrupted map and cannot be fixed by blindly copying the actual hash. |
| OCCUPANCY_PRODUCER_NOT_EXCLUSIVE | occupancy_topic | APFPlanningProvider.tick requires exactly one producer (0 also produces this reason). Bringup now supplies lane_occupancy_node and checks for an existing owner before starting. |
| OCCUPANCY_STALE_OR_MISSING | occupancy stamp_s and receive wall time | Both must be within .5 s. Source time is LiDAR time, not timer publication time. Missing/failed scans remain UNKNOWN. |
| OCCUPANCY_UNVERIFIED | occupancy JSON | verified=true, evidence, frame_id=map required. New measured candidates deliberately remain false because visibility/distance/velocity/prediction qualification is missing. |
| UNCALIBRATED | calibration file, lane pixels, ground plane | project_boundaries requires validated intrinsics/optical transform/base_from_camera, matching frame/size, actual ground plane, calibration validity and evidence. Pixel geometry is never treated as meters. |
| VEHICLE_MODEL_UNVERIFIED | evidence_path.vehicle_model | Reviewed footprint half_length=2.9 m, half_width=1.4 m and wheelbase=2.84 m required. Numeric defaults do not prove MORAI vehicle geometry. |

Status now exposes input_diagnostics.actual_map_hash, evidence_map_hash,
current_gate_rejections, lane_context, projection_reason, fusion validation blockers,
occupancy reasons/lanes and source stamps. Terminal rejection_reasons can remain
latched after input repair; current_gate_rejections separates present readiness
from the saved STOP. This never clears STOP automatically.

## Measured occupancy producer

lane_occupancy_node subscribes to PointCloud2 /lidar/points, exact-stamp normalized
/tf and /tf_static, /localization/odometry and existing fusion diagnostics.
Output is std_msgs/String JSON on /perception/lane_occupancy (Bringup occupancy_topic
can remap both producer and consumer). It uses existing strict cloud/TF validators,
ground plane estimator, generic voxel clusters, Tracker, fit_velocity and MGeo matcher.
It preserves non-person objects and single-return candidate obstacles. Invalid cloud,
TF lag, time skew, unknown ground, nonplanar pose, overflow and clock rewind do not
produce a clear region. Unresolved scans wait for their exact TF; no latest-TF fallback.

Outputs: source and generation timestamps, actual map hash, base object sizes,
map-frame track centers/radii/ages, provisional motion fits, per-current/left/right
candidate lane occupancy and observed ground cells. Lane IDs are explicitly map-match
candidates until map-camera alignment is reviewed. A missing neighbor is UNKNOWN.
Fusion observations are attached separately; unregistered camera boxes and MORAI
/object_status ground truth are not silently promoted into sensor measurements.

IMPORTANT: qualified free-space generation is NOT implemented. Ground returns do
not certify the space between rays or behind an occluder. Therefore the producer
always emits verified=false, empty coverage_polygon_m, prediction_horizon_s=0 and
unverified distance/velocity flags. Confidence is 0 (no calibrated confidence),
provenance REAL_SENSOR_UNVERIFIED. There is no parameter to unlock these fields.
A visibility/occlusion model, dynamic uncertainty bounds and reference-measurement
qualification must be implemented and reviewed before APF can drive using this source.
This is a real sensor input implementation, not a completed safe-clear classifier.

The APF adapter accepts these unverified observations for diagnosis while rejecting
any REAL_SENSOR_UNVERIFIED packet that claims verified=true. Existing verified input
contracts and all footprint, curvature (0.1604669), steering-rate, permission and
return checks remain. Synthetic fixtures never become live evidence.

## Stop and maneuver chain

Existing Planning selects final /planning/local_path and /planning/target_speed.
Path blocker -> AVOIDANCE_CHECK -> zero speed and empty final path -> existing Control
brakes. Approval additionally waits for measured speed <.1 m/s. The existing .5 s
evaluation timeout still latches STOP; it is not extended to assume braking success.
Approved complete maneuver uses existing APF/Frenet -> lane change -> adjacent follow
-> return. Sensor loss, unknown coverage, invalid permission, geometry failure or
blocker loss remain terminal STOP. No automatic restart after obstacle disappearance.
Current default inputs cannot reach approval, including on visually empty roads.

## Actual observations in this session

Artifacts are local_data/apf_input_audit/before.json, occupancy_live_fixed.json and
stop_output.json. No live launch/Control was restarted or drive requested.
The new occupancy node was temporarily connected to the real existing sensor domain
for an 8-second input-only check after verifying no occupancy owner existed, then
stopped. Production startup belongs to the existing Bringup.

- Camera and LiDAR/Localization were live; 28,800-point clouds, frame /lidar.
- CameraInfo width/height=0, K all zero, stamp=0. This is not usable calibration.
- YOLO model connected, NO_DETECTIONS during the sampled scene. Detection recall
  and pedestrian distance/risk are not validated by this observation.
- Fusion reports CALIBRATION_MISSING, BRAKING_UNVERIFIED and all four reference
  validation categories unverified. Saved calibration.candidate.json is explicitly
  verified=false and lacks complete base extrinsics; it was not promoted.
- Successful occupancy samples used exact-stamp TF, found 6 generic object candidates
  and 682 observed ground cells. Some scans report exact-TF extrapolation delay;
  they publish UNKNOWN, not old data as fresh.
- Actual map link_set SHA256:
  5a320108492b383077aa0343af3a02e75e0e39af839fce99904aabccdf8e5566
- Candidate current lane A219BS010380. Its source NGII L_LinkID/R_LinkID are both
  empty and the converted link has no adjacent-link metadata. No adjacency or
  lane-change permission was invented from geometric proximity.
- Existing live Planning STOP, target speed=0. Control accel=0, brake=.8,
  front_steer=0. Exactly one /ctrl_cmd owner control_node; local_path and target_speed
  each have one planning_node owner. This proves current STOP command output,
  NOT obstacle-triggered physical deceleration or stopping distance.

## Remaining work before live maneuver approval

Obtain active MORAI camera/LiDAR configuration and reference calibration artifacts;
validate time/coordinate registration, distance/velocity/TTC and actual braking.
Review map origin/alignment, boundary/corridor geometry, vehicle footprint and both
outbound/return permissions. Supply real adjacency where the current map lacks it.
Implement/qualify observed free-space and occlusion/prediction coverage, including
vehicles and moving objects. Validate track size/position/motion and missed detections.
Then test clear driving, obstacle-triggered measured braking, approved APF, adjacent
follow and return in MORAI at low speed. None of those live driving acceptance steps
is claimed complete here. The known separate Control SIGINT shutdown STOP issue
also remains outside this change; current watchdog and control algorithms are untouched.

## Run

Validation: 889 tests passed, 4 skipped (plus 379 subtests) using the container's
YOLO runtime Python and PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 to avoid Humble's legacy
launch_testing plugin conflicting with the installed pytest. An initial system
Python run lacked ultralytics; those environment failures were not counted as passes.
In isolated ROS_DOMAIN_ID=98 the installed APF Bringup was actually launched:
Planning, target speed, Control and occupancy each had exactly one expected owner;
target speed remained zero and Control brake .8 with sensor inputs absent.
Artifact: local_data/apf_input_audit/bringup_isolated.json and .log.
This isolated startup test is separate from the real input-only observations above.

Inside Dev Container:

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select edgenode_perception edgenode_bringup
source install/setup.bash
ros2 launch edgenode_bringup autonomy.launch.py planning_mode:=apf
```

Use start_localization:=false if retaining the existing Localization. Existing
Planning/Control/perception owners must first be stopped via their owning launch;
preflight intentionally refuses duplicate startup. No enable_drive request is
appropriate with the current blockers. Existing running Python nodes must be
restarted via Bringup to load these source changes.
