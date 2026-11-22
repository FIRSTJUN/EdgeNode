# Existing autonomy Bringup: normal / APF

Current mode mapping: `apf` / `apf_simple` now select first-stage LiDAR avoidance;
`apf_lane` preserves the earlier lane policy. See edgenode_perception/docs/apf_simple.md.

2026-11-10. Deployment wiring implemented; live driving acceptance NOT completed.

## Humble preflight compatibility fix

The graph-only probe no longer calls rclpy.spin_once or creates a global executor.
DDS discovery runs independently; the probe waits two seconds, checks context health,
then queries publisher/node ownership directly. Initialization and graph exceptions
abort configure before any operational Node action is created. Probe/context resources
are cleaned up on success and failure. This avoids the reported AttributeError: __enter__
in global executor creation without changing Planning, Control or APF algorithms.
Eight Humble tests passed in isolated ROS_DOMAIN_ID=97, covering both modes,
retained Localization, duplicate publishers and graph query failures.
After rebuilding edgenode_bringup, both installed launch modes were run for ten
seconds each in ROS_DOMAIN_ID=98. Both passed preflight and reached Planning ready
and Control ready with driving disabled. Logs: local_data/bringup_preflight_fix/normal.log
and apf.log. No MORAI sensors or driving were involved. During the test's deliberate
process-group SIGINT termination, existing node cleanup errors were observed,
including Control publishing after context shutdown (RCLError). This preflight fix
does not fix or validate the separate shutdown STOP delivery path.

## Build and run (inside Dev Container /workspace)

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select edgenode_planning edgenode_perception edgenode_control edgenode_bringup
source install/setup.bash
# Choose ONE command. Current session retains Localization:
ros2 launch edgenode_bringup autonomy.launch.py planning_mode:=apf start_localization:=false
# Legacy local-path operation:
ros2 launch edgenode_bringup autonomy.launch.py planning_mode:=normal start_localization:=false
```

For a fresh session, omit start_localization:=false: the same Bringup starts Localization too.
Retained Localization is intentionally outside this launch's shutdown ownership. MORAI stays external.
Do not run the old apf_planning_integration launch simultaneously. No extra controller or shadow launch is required.
Startup preflight refuses existing Planning/Control publishers, APF proposals and conflicting managed perception nodes.
If retained perception nodes conflict, shut down their owning launch before starting this one. Nothing is killed by preflight.
Concurrent starts after preflight remain a ROS graph race; APF checks source exclusivity during operation and latches STOP.
ROS graph ownership is not an access-control boundary against arbitrary external command publishers.

## Configuration and activation

Both modes start enable_drive=false and issue zero target speed; drive activation is separate from safety approval.
normal preserves the legacy Planning behavior and does NOT provide the APF obstacle safety contract.
Use apf for the obstacle safety/avoidance chain. It is intentionally blocked with default unverified configuration.

APF arguments: map_dir, model_path, fusion_config, camera_calibration_path,
fusion_evidence_path, evidence_path, occupancy_topic (default /perception/lane_occupancy).
fusion_config must use pedestrian_fusion_shadow_node.ros__parameters, matching the existing executable name.
It supplies measured LiDAR frame/calibration/deceleration settings; evidence paths alone do not substitute for these checks.
No calibration_verified or occupancy validity flag is forced by Bringup.
The installed pedestrian_fusion.yaml remains unverified and braking_decel_mps2=0.
The existing fusion executable has 'shadow' in its historic name; this Bringup consumes its diagnostic result directly.
No additional shadow system is started.

After independent sensor/map/permission validation, inspect /planning/apf_provider_status,
/planning/apf_status, /perception/pedestrian_fusion_diagnostics and require fresh verified NORMAL readiness.
Only then may the operator explicitly request motion with the existing interface:

```bash
ros2 param set /planning_node enable_drive true
```

This parameter does not approve a path or clear a STOP latch. Requesting motion with missing inputs latches STOP.
A terminal STOP requires cause correction and a deliberate whole-Bringup stop/restart while stationary,
then a new explicit drive request. Obstacle disappearance and parameter toggles cannot clear the latch.
/planning/apf_emergency_stop (std_msgs/Bool true) latches APF STOP.

## Operational chain

YOLO person detector + exact-time LiDAR/TF + odometry -> fusion diagnostics.
OpenCV lane geometry + MGeo + reviewed lane/road/permission evidence + independent occupancy
-> existing APFPlanningProvider (APF/Frenet generation and footprint/curvature/return checks)
-> /planning/apf_proposal -> existing Planning APFPathSelection.
Planning publishes original reference separately; provider and fusion use that reference even while STOP empties the final path.
Only Planning publishes /planning/local_path and /planning/target_speed.
Only the unchanged control_node publishes /ctrl_cmd, using the existing Pure Pursuit, PID and watchdogs.

Verified clear path -> NORMAL. In-path blocker -> AVOIDANCE_CHECK (zero speed, empty final path).
Approved complete maneuver -> LANE_CHANGE_OUT -> ADJACENT_LANE_FOLLOW -> LANE_RETURN -> NORMAL.
Failed approval, stale inputs, unknown occupancy/permission, lost blocker during evaluation or emergency -> latched STOP.
Control receives zero speed/empty path and brakes; stale Planning/odom/status still trigger its watchdog.
A managed process exit shuts down the entire launch; Control retains its shutdown STOP behavior.
This is not a hardware emergency-stop guarantee if Control is forcibly killed or the transport fails.

## Evidence and blockers

Git comparison used local origin/main (HEAD 74e3ee9); no network fetch or remote synchronization was performed.
Before this work the working tree already contained substantial Planning/APF/Frenet, fusion/lane,
Control watchdog/tracking and Localization changes. Those changes were retained; no algorithm rollback.
This work changes existing autonomy.launch.py, bringup package dependencies, launch tests and this document.
Original GitHub Bringup started Localization, one Planning and one Control. Local crosswalk startup is retained.

Isolated ROS_DOMAIN_ID=97 tests: 580 passed, 4 skipped across Bringup, Planning,
Control node and APF Planning policy. Synthetic tests cover normal/avoid/return, STOP latch,
unknown occupancy, permission/track loss, single Control path tracking and actual DDS preflight conflict.
These are not real sensor detection or MORAI driving evidence.

Remaining live blockers:
- YOLO person detection recall and missed detections in current K-City; this is not a general-object detector.
- Camera/LiDAR extrinsic/intrinsic, exact-time TF, ground plane, distance/velocity/TTC and measured braking validation.
- Pixel-only K-City OpenCV profile does not establish road coordinates or adjacent lane observations.
- Reviewed MGeo road/corridor mapping and both outbound/return lane-change permissions.
- A live lane_occupancy_node is now started by APF Bringup. It reports measured obstacle/ground
  candidates with verified=false. A qualified observation/occlusion model with
  coverage, prediction horizon, tracks, timestamps and REAL_REVIEWED provenance is required.
  No empty occupancy or example evidence is manufactured to unlock motion.
- End-to-end live acceptance: clear driving, actual obstacle risk, stop distance, approved lane change,
  original-path return and single /ctrl_cmd owner must still be observed in MORAI.

Without those checks, deployment can start disarmed and report rejection reasons; actual APF driving is NOT approved.
