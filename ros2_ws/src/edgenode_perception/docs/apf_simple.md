# First-stage LiDAR APF in existing Bringup

Current measured qualification requires generated schema-2 evidence; see [apf_motion_measurements.md](apf_motion_measurements.md) for the current tracker, source contracts, actual observations and measurement procedure. Handwritten verification flags are not accepted.

The latest requested mapping is:

| planning_mode | Policy | Required inputs |
|---|---|---|
| normal | Existing baseline | Existing Planning/Control inputs |
| apf | First-stage static LiDAR avoidance | Qualified LiDAR, vehicle, braking, visibility, original route |
| apf_simple | Alias of apf | Same first-stage policy |
| apf_lane | Preserved second-stage lane maneuver policy | Original camera/fusion/lane/MGeo/permission gates |

This supersedes the earlier documentation where `apf` meant the lane policy.
No Control algorithm, gains or watchdog was changed. Only the existing control_node
publishes /ctrl_cmd. No APF controller, command gate or new shadow system is started.
Startup remains enable_drive=false. Existing live processes were not restarted or enabled.

## First-stage implementation

Existing LaneOccupancyNode supplies exact-time transformed LiDAR measurements,
generic obstacle clustering (not person-shape filtering), map positions, radii and
short-window motion fits. It additionally calculates a conservative .5 m support
grid from this scan only. At least four actual ground returns are required per cell.
Measured obstacle cells and angular shadow wedges behind them are excluded. Gaps
are never filled; an enclosing convex hull is never a visibility proof. Every
swept body bounding box, expanded by .6 m longitudinally and .8 m laterally for tracking/heading error, must fit this observed grid. Only cells
wholly inside the known current ego body are exempt from visibility checks.

This measured-support model itself needs independent scene/sensor qualification;
its existence is not proof that all object heights/materials can be detected.
The original lane occupancy verified/measurement fields remain unchanged. First-stage
qualification uses separate simple_* fields and a different Planning packet contract.

SimpleManeuverPolicy checks four fresh exclusive sources: odometry, original local
path, global path and occupancy. No OpenCV, camera calibration, adjacent lane ID,
road corridor or lane-change permission is required. APFPlanningProvider.frame skips
map-camera projection in this mode. The existing MORAI world/ego/Control owner check
is still enforced by Planning before motion.

State behavior exposed on /planning/apf_status and /planning/apf_provider_status:
NORMAL -> OBSTACLE_DETECTED (zero speed) -> AVOIDANCE -> RETURN -> NORMAL, or STOP.
Legacy internal states LANE_CHANGE_OUT/ADJACENT_LANE_FOLLOW/LANE_RETURN are retained
for Planning FSM compatibility only. They do not certify actual lanes or road-rule
permission. `behavior_state` gives the first-stage names.

In-path static obstacle detection stops before approval. Measured speed must drop
below .1 m/s. The existing .5 s AVOIDANCE_CHECK deadline remains; slow braking or
long evaluation results in terminal STOP, not an optimistic extension.
The existing APF/quintic Frenet generator evaluates left/right attempts over received
30/40/50 m route windows without extrapolation. Invalid individual candidates are
rejected while other candidates are inspected. Full outbound/hold/return geometry
must pass the existing max curvature .1604669, curvature-jump and steering-rate checks,
vehicle footprint clearance, uncertainty envelope, stopping preview and observed-grid
coverage checks. No safe complete return path -> STOP.

The chosen plan and original global-route digest/local reference are retained.
Every remaining path is rechecked against fresh occupancy. Tracking loss, route
change, missing blocker, nonstatic motion or stale observation -> STOP. Return
requires the rear body to have cleared the blocker; completion requires original
route alignment. The final path is published only by existing Planning through
/planning/local_path; the same Pure Pursuit/PID instance follows it.

## Qualification and dynamic objects

First-stage operation is restricted to a controlled static MORAI K-City scene.
`simple_evidence_path` is a reviewed manifest, not an enable flag. The example
config/apf_simple_evidence.example.json is intentionally unverified and cannot
unlock anything. A real manifest requires:

- scope MORAI_KCITY_CONTROLLED_STATIC, REAL_REVIEWED provenance and ROS-clock expiry;
- recorded vehicle, braking, LiDAR registration, distance/velocity and visibility
  reference checks with sample counts, numeric acceptance metrics and SHA256-bound
  actual measurement artifacts;
- validated safety envelope half-length=2.9 m, half-width=1.4 m, wheelbase=2.84 m;
- measured lower-bound deceleration at existing brake=.8, upper-bound latency (the policy also uses at least 1.3 s for sensor/proposal/watchdog delay),
  velocity error bound, uncertainty growth and a qualified prediction horizon;
- the registered LiDAR frame and base_from_lidar matrix, matched to live exact TF
  within .001. A nominal mounting offset is not substituted for live TF.

Any track without valid temporal history is unknown. Speed estimate plus the
reference-validated error bound must be <=.05 m/s to admit a stationary hypothesis.
Even that small bounded drift is inflated over the entire maneuver duration in the
collision check; it is never replaced with exact zero velocity. Faster/moving or
uncertain objects STOP. This is not a dynamic-obstacle planner and does not certify
future entrants into an uncontrolled area. Empty detections do not establish safety:
measured, independently qualified full-body observation is still mandatory.
The original OCCUPANCY_*_UNVERIFIED reasons remain meaningful for second-stage
qualification; first-stage simple_rejection_reasons show its own actual requirements.

## Remaining actual blockers and how to resolve them

No approved manifest was found or created. Accordingly the default launch stays
WAITING_INPUT (or terminal STOP if motion is requested). Camera/lanes no longer block
this policy; missing physical evidence still does.

1. Vehicle/braking: read the active MORAI vehicle specification and verify its
   geometry lies within the reviewed envelope. In a controlled manual simulator
   test log actual ego speed and existing brake=.8 over repeated low-speed stops;
   derive worst latency, conservative minimum deceleration and measured stop distance.
   Match the active vehicle/scene, not a guessed generic car value.
2. LiDAR registration/distance: compare known physical targets against exact-time
   LiDAR/TF/Localization coordinates and size envelopes. Bind the reviewed mounting
   transform, target definition, samples and residuals to measurement artifacts.
3. Motion: collect stationary and moving-target runs. Validate velocity error,
   tracking continuity, size/radius bounds and uncertainty growth. A moving target
   must STOP; a single scan cannot prove stationary motion.
4. Visibility: independently label visible ground and hidden regions around target
   sizes/materials at both candidate paths and return distances. Validate this exact
   support-grid/shadow method, missed objects, low obstacles, slopes and sensor range.
   Record the controlled scene's validity scope and horizon. If required cells are
   absent, improve real sensor coverage or use a suitable test location; never fill
   those cells or shrink the footprint merely to get approval. `simple_audit.coverage`
   reports a first missing base-frame cell when a candidate is audited.
5. Only after independent evidence review may the operator supply the manifest,
   start disarmed, inspect fresh NORMAL readiness, then explicitly request drive.
   A STOP latch requires cause correction and deliberate new Bringup session; obstacle
   disappearance does not restart motion. Do not enable with current missing evidence.

Previous actual input observations are recorded in local_data/apf_input_audit:
28,800-point clouds, exact-stamp TF, unverified generic object measurements and an
existing Control STOP output accel=0/brake=.8. These do NOT establish first-stage
vehicle/braking/visibility qualification. No actual APF driving success is claimed.

## Build and run inside Dev Container

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select edgenode_planning edgenode_perception edgenode_bringup
source install/setup.bash
ros2 launch edgenode_bringup autonomy.launch.py planning_mode:=apf
```

If Localization is retained, append start_localization:=false. Stop the owning old
Bringup before a new one; duplicate owners are rejected. After actual independent
qualification, pass simple_evidence_path:=/workspace/path/to/reviewed_manifest.json.
For the preserved second-stage lane policy use planning_mode:=apf_lane.

## Validation results and changed files

Full regression: 899 tests passed, 4 skipped, plus 379 subtests, including the existing
lane-policy and Control tests. Synthetic first-stage scenarios verify clear reference
tracking, both candidate sides, approved avoidance/hold/return, immutable original
route, unknown coverage/motion rejection, qualification mismatch and permanent STOP.
The example and temporary synthetic manifests are not real measurement evidence.

The installed command planning_mode:=apf was also started in isolated ROS_DOMAIN_ID=98.
It launched only crosswalk, Localization, Planning, Control, occupancy and APF Provider;
no lane/YOLO/fusion nodes. local_path and target_speed each had one planning_node owner,
ctrl_cmd had one control_node owner, occupancy had one lane_occupancy_node owner.
No sensors in that domain -> WAITING_INPUT with explicit missing-evidence/input reasons,
zero target speed and brake=.8. Artifact: local_data/apf_simple_validation/bringup.json
and bringup.log. This is a startup/safety-output check, NOT MORAI driving validation.

Files changed for this first-stage task (pre-existing local work was preserved):

- edgenode_bringup/launch/autonomy.launch.py
- edgenode_bringup/test/test_autonomy_launch.py
- edgenode_bringup/docs/apf_bringup.md
- edgenode_planning/edgenode_planning/planning_node.py
- edgenode_planning/edgenode_planning/apf_path_selection.py
- edgenode_planning/test/test_apf_path_selection.py
- edgenode_perception/edgenode_perception/apf_planning_provider_node.py
- edgenode_perception/edgenode_perception/lane_maneuver_shadow_node.py
- edgenode_perception/edgenode_perception/lane_occupancy.py
- edgenode_perception/edgenode_perception/lane_occupancy_node.py
- edgenode_perception/edgenode_perception/apf_simple_policy.py (new)
- edgenode_perception/edgenode_perception/apf_simple_evidence.py (new)
- edgenode_perception/config/apf_simple_evidence.example.json (new)
- edgenode_perception/setup.py
- edgenode_perception/test/test_apf_simple_policy.py (new)
- edgenode_perception/test/test_apf_simple_evidence.py (new)
- edgenode_perception/docs/apf_simple.md (this file, new)
- edgenode_perception/docs/apf_live_inputs.md
