# Drive diagnostics and bounded MORAI run-test

`record` and `analyze` are subscriber/parameter-query modes. The separately
requested `run-test` mode can change Planning parameters as described below. It does not start or
restart Autonomy, MORAI, RViz2 or Route Editor, set parameters, enable driving or
publish `/ctrl_cmd`. Start recording while `enable_drive=false`; the tool refuses
to start unless it can confirm that value. One recorder per container/domain is
allowed. The operator alone controls any subsequent drive.

## Record in the existing autonomous container

```bash
cd /home/han/EdgeNode
docker compose exec autonomous bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
ros2 param get /planning_node enable_drive
ros2 param get /planning_node max_drive_speed_kmh
python3 -B /workspace/tools/control/drive_diagnostics.py record --duration 120
```

First trial: manually confirm a cap <=1 km/h, `MATCHED`, fresh GPS/IMU/pose/local
Path, coherent frames and small tracking error **before** independently enabling.
A high cap does not prevent passive recording, but preparation_ok remains zero.
No parameter-changing or drive-enabling command is supplied by this tool.
`preparation_ok=1` is a limited data check, not authorization or proof of safe driving.
It requires the observed enable flag to remain false; it becomes zero during a drive.

Ctrl-C ends **only recording**, flushes files and produces plots; it does not stop
the vehicle. Stop driving independently before ending a trial. Duration limits
also end only the recorder. Keep the existing emergency/manual stopping method.

## Files

A new UTC-named session directory under `/workspace/local_data/drive_diagnostics`
(host `/home/han/EdgeNode/local_data/drive_diagnostics`) contains:

- `messages.jsonl`: every received message, relative monotonic receive time,
  wall receive ns, ROS receive ns and original message header stamps where present.
- `paths.jsonl`: full XYZ path geometry, frame and SHA256 ID. Identical geometry is
  stored once; each path receive event retains its own header and geometry reference.
- `metadata.json`: parameter snapshots before/after, topic counts including zero,
  publisher counts, node list and recording duration. `/parameter_events` records
  intermediate changes and is replayed into time-aligned parameter state.
- `aligned.csv`: causal 10 Hz latest-value alignment, ages and independent XY
  projection/heading error. No future samples are used; blanks mean unavailable.
- `events.jsonl`: Planning/matching state transitions with ~5 seconds of preceding
  aligned samples. Initial state is a baseline, not proof of an incident transition.
- `overview.png`: common time axis for speed, error, heading, normalized commands,
  actual Ego wheel angle, measured yaw rate/IMU gyro and sensor ages.
- `trajectory.png`: route/trajectory overview and vehicle-area zoom.
- `summary.json`: speed maxima, tracking extrema, matching transitions and inferred
  stop-pattern observations. The script does not declare a root cause automatically.

Requested topics are all subscribed, with optional Ego status. Additional status,
FSM, progress index/arc, current link, target-left/forward and parameter events
help distinguish fixed-route progress from map matching. Sensor-compatible best
effort QoS receives both best-effort and reliable publishers, but this is not a
lossless DDS/rosbag guarantee. Raw counts and source stamps support loss/latency checks.

Travel bearing uses roughly 1 second of EKF displacement and requires >=0.10 m;
stationary jitter has no reported direction. That bearing is not independent GPS
truth. Raw GPS and Ego status permit later independent comparison. GPS maximum
speed is an observed measurement (potentially noisy), not certified true speed.
Yaw differences are wrapped to +/-180 degrees. Ego wheel angle is in degrees,
IMU gyro in rad/s (also exported as deg/s); commands are normalized.

The monitor compares frames before projecting onto a local Path. It records stale
values with explicit ages instead of silently treating them as new. Raw source
header time is separate from receive-time alignment; clock offsets/network delay
can still limit causal conclusions. GPS Float32 has no acquisition timestamp.

`safe_stop_pattern_observed` means a recent command has accel=0, brake>=0.79 and
front_steer=0. Inferred stop reasons are geometry/freshness comparisons with known
runtime thresholds or documented defaults when unavailable. They do not establish
that the loaded controller executed a particular branch or that brakes physically
stopped the vehicle. Target=0 normal braking can have brake=0.65. Compare raw event
timing and Ego response before calling a sample a violation.

Paths already far from the vehicle when recording starts cannot reveal when the
original departure occurred. `first_path_error_limit_exceeded_s` is a recording
coordinate, not necessarily incident onset; inspect the accompanying already-
excessive-at-first-sample flag. Later analysis must separate measured facts,
plausible explanations and unobserved actuator/vehicle dynamics.

## Offline replay and tests

```bash
python3 -B /workspace/tools/control/drive_diagnostics.py analyze \
  /workspace/local_data/drive_diagnostics/SESSION_UTC
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 \
  python3 -m pytest -q -p no:cacheprovider \
  /workspace/tools/control/test_drive_diagnostics.py
```

The diagnostic output directory is Git-ignored. No ROS package rebuild is needed.
The recorder imports existing ROS2 messages and uses installed matplotlib with
an offscreen backend; it needs no GUI connection or new package installation.


## Bounded `run-test` (new, opt-in parameter writes)

```bash
# Read-only preparation and recording; no parameter changes:
python3 -B /workspace/tools/control/drive_diagnostics.py run-test \
  --max-speed-kmh 1.0 --duration 10 --check-only
```

Without `--check-only`, every motion gate must pass. The operator must additionally
supply **both** `--operator-pause-ready` and `--confirm-morai-simulator` after
personally confirming that MORAI is visible and can be paused immediately, and
that these ROS topics control the simulator rather than a real vehicle. These
flags are human attestations, not automatic verification of operator presence.
Missing attestations never enable driving. They do not bypass any data check.

The bounded mode checks duplicate node names, exactly one required node/publisher,
GPS/IMU header advancement and header age against ROS time, sensor data validity,
EKF_READY, GLOBAL_PATH_READY, fresh MATCHED and its configured distance limit,
consistent frames, local distance <=2 m, heading <= the existing configured limit
and <=80 deg, GPS feedback mode/rate, and a stationary vehicle before starting.
Critical Watchdogs must be declared and <=0.6 s. Clock mismatch fails closed.
One second of continuously healthy preparation is required; unready preparation
blocks after 5 seconds. Missing parameter snapshots also block activation while
still allowing evidence to be recorded.

Only then does it atomically set Planning enable=false, requested speed cap <=1
km/h and drive_duration_sec <=10 s, and read back all three before attempting true.
Planning must use wall time for the independent short lease. Live parameter reads
are polled at ~5 Hz; source/geometry checks run on each recorder loop. Speed above
the requested cap, excessive target speed, match loss, source timeout or invalidity,
a changed cap/lease, a closed Planning gate or duplicate publisher aborts the test.
No CtrlCmd publisher, restart, route reset, matching threshold change or Watchdog
relaxation is performed. Runtime cap and shortened lease are **not** restored to
old potentially unsafe values after the test.

The monotonic drive deadline starts at the enable request, including acknowledgement
latency. Stop uses enable=false, readback verification and repeated disable attempts.
It requires fresh target=0, accel=0, brake>=0.6, front_steer=0 and GPS/Ego (if present)
speed <=0.1 km/h for one second. An unresolved enable request cannot be declared
safely stopped. A stop timeout warns to **manually pause MORAI immediately**.
Ctrl-C/SIGTERM and recording errors attempt disable while the ROS executor remains
alive. Process kill, power loss, OS stalls, clock/server faults and physical braking
latency cannot be eliminated by this Python supervisor; Planning's short lease is
an independent fallback, not proof of immediate braking. A stop/cleanup observation
period extends recording beyond the requested <=10 s drive interval.

Exit status: 0=completed and stop confirmed (or check-only ready), 2=blocked/failed,
3=stop unconfirmed. `metadata.json` contains the state-machine events and confirmation
flags; `run_test_report.md` summarizes the attempt. A blocked preflight does not
claim a dynamic stop test was completed. Subscriber-only modes retain their behavior.

### Why the earlier local error was 19.55 m

For saved session `20261107T170906_600813Z`, the vehicle XY was
(13.558927, 1100.085203). The full global route distance was 0.333455 m,
but the emitted local path started at (23.331702, 1117.016837), 19.549613 m away.
Local message reception was only ~18 ms before the last Odometry reception; both
frames were map. Control independently reported 19.549612 m.

The retained progress was index 96 / arc 106.071101 m, while an unconstrained
projection gave index 77 / arc 86.522839 m. Re-extracting with the retained progress
reproduced the emitted local start and distance exactly. The nondecreasing-arc
constraint excludes points behind retained progress even when the vehicle is now
back there. Therefore the number is distance to a trimmed local segment **ahead**,
not 19.55 m lateral departure from the global route or a stale message.

The trigger that left progress ahead (e.g. manual repositioning after an earlier
run) is not established by the saved interval. The same class of mismatch persists
in the later live check, at a different vehicle position: local ~9.435 m versus
global ~0.145 m. This blocks `run-test`; no limits or enable parameters were changed.

Do not remove the monotonic-progress constraint or search the entire looping route
on every update; that can jump to a different leg at a crossing. A future minimal
fix should provide an explicit, drive-disabled relocalization/route-reinitialization
operation that resets **both** progress index and arc, anchored to a verified current
matched link and direction. This task adds no such algorithm/reset operation, and
does not automatically restart Planning or reposition the vehicle.


## Target cap versus measured-speed abort limit

Planning `max_drive_speed_kmh` limits the requested target, not instantaneous
vehicle speed. Closed-loop response and the ~5 Hz GPS interval measurement can
produce overshoot even when the requested target never exceeds its cap.

The supervisor defaults remain unchanged: the measured abort threshold equals
`--max-speed-kmh` and **any** GPS/Ego exceedance stops the test immediately.
No smoothing, persistence delay or noise allowance was added. New reason codes
separate `ego_speed_missing`, `ego_speed_stale`, `ego_speed_invalid` and
`ego_speed_excessive`; speed abort events include both limits, values and ages.

An explicit `--measured-speed-limit-kmh` can separate a lower target from the
actual abort threshold. It must satisfy target <= measured limit <= **1 km/h**.
It never permits a target/measurement safety limit above 1, and does not alter
Control/Planning safety algorithms, path limits or freshness checks. For a later
separately prepared test, a target 0.8 and measured limit 1.0 provide headroom
without increasing the original first-test absolute limit. Without this explicit
option, target 0.8 still means an immediate measured-speed abort above 0.8.

```bash
# Preparation only; does not change parameters or activate driving:
python3 -B /workspace/tools/control/drive_diagnostics.py run-test \
  --max-speed-kmh 0.8 --measured-speed-limit-kmh 1.0 --duration 10 --check-only
```

Operator/MORAI confirmations remain mandatory for any actual run. This is not a
guarantee that a moving vehicle cannot briefly overshoot before braking; the
supervisor reacts to observations and verifies the subsequent stop.

`summary.json` now reports Ego maxima from **all raw messages**, with the old
10 Hz sampled maximum separately named `max_aligned_ego_speed_kmh`. High-rate
peaks between CSV ticks must not be discarded. Original historical logs are not
rewritten by the postmortem tool below.

```bash
python3 -B /workspace/tools/control/analyze_speed_abort.py \
  /workspace/local_data/drive_diagnostics/SESSION_UTC
```

This offline-only script writes a new `speed_abort_analysis/` subdirectory with
source-file hashes, timestamp audit, ~50 Hz causal CSV and abort zoom graphs.
It neither initializes ROS nor accesses live parameter services.


## Planning activation handshake (second-run timing correction)

An accepted/read-back `enable_drive=true` only acknowledges a parameter. Planning
runs at 20 Hz; its previous `DISABLED/READY/target=0` can still be the latest
received topic values. The supervisor now remains ENABLING until it has all of:

- successful true parameter readback;
- drive_status=ACTIVE, FSM=NORMAL_DRIVE or OBSTACLE_AVOID, and a positive target
  within the verified cap;
- all three topic values received after this enable request and each younger than
  the existing 0.6 s freshness bound.

There is no fixed sleep or unconditional startup grace. Transition occurs as soon
as evidence is complete. The existing 1-second activation deadline is retained and
the overall <=10-second deadline still starts at the original enable request.
Sensor/speed/path/matching/parameter failures are checked throughout waiting.
Fresh explicit NOT_READY, INVALID_CONFIG, EXPIRED or a stopping/error/waiting FSM
rejects activation immediately. A queued DISABLED/READY is not proof of rejection;
if no activation confirmation arrives within the deadline, disable is attempted.
Once DRIVING is confirmed, any gate closure, non-motion FSM or stale gate topic
still triggers immediate abort. The state/FSM ages and receive epochs are stored
with activation and stop events. Future events.jsonl includes drive_status and FSM
transitions, including bursts shorter than the 10 Hz CSV sample interval.

Preparation logs now distinguish `current_planning_cap_kmh`,
`requested_target_cap_kmh` and `measured_abort_limit_kmh`. The current value can be
1.0 while a pending request is 0.8. The ENABLING event includes the cap/lease that
were actually set and read back. No limit is assumed applied at preparation time.

A Float32 target 0.8 is encoded as 0.800000011920929. Active target validation uses
the same Float32 cap representation rather than an arbitrary epsilon. This does
not modify the double parameter, measured GPS/Ego abort bound, stationary input
threshold or any Control/Planning safety threshold.

The second saved run (`20261107T211032_940047Z`) confirmed true at 1.820152 s, but
the old supervisor aborted at 1.820676 s on a DISABLED received at 1.790931 s.
Planning subsequently emitted target~0.8 / ACTIVE / NORMAL_DRIVE at
1.842027 / 1.842536 / 1.843030 s. Thus it did not refuse driving. The old abort's
false parameter event followed at 1.846439 s. The brief ACTIVE interval is absent
from the 10 Hz aligned CSV; raw message timing is authoritative for this incident.
Offline replay of the unmodified raw data with the new supervisor confirms
DRIVING at 1.843030 s without the spurious early disable. That replay stops before
the old runner's own false event and is not evidence of a successful new drive.


## Passive stop-incident capture for a manual 60-second session

Use `record --duration 120` while enable_drive=false **before** an operator's
separately managed drive. Do not use run-test to diagnose an intended 60-second
manual lease: run-test deliberately sets its own <=10-second lease. Passive record
never changes drive_duration_sec, enable_drive or control parameters.

In addition to raw data and FSM/matching transitions, events.jsonl now records:
positive target becoming zero, a fresh Control stop-command pattern, a measured
speed crossing <=0.1 km/h, and a later enable true->false parameter event. Each
has its own receive time, current context and preceding ~5 seconds of samples.
A low-speed crossing alone is not proof of sustained standstill. Missing/NaN
measurements never fabricate a physical-stop event. Parameter events do not name
the service caller, so manual/automatic attribution needs operator context or the
runner's own events. Control branch inference is not direct internal telemetry.

Start/stop the recorder separately from the vehicle; Ctrl-C does not stop motion.
After the operator has stopped/disabled driving, allow a few seconds of post-event
recording before ending it. This workflow does not restart existing nodes.

## Steering/speed evidence review

The recorder also subscribes to `/planning/corner_speed_profile` (String JSON),
`/planning/recommended_speed`, `/planning/speed_curvature` and
`/planning/speed_max_curvature`. The profile's receive age is retained. Its absence
in an old recording is missing evidence, not proof of absent corner braking.

`analyze_steering.py SESSION --output NEW_DIRECTORY [--compare BEFORE_SESSION]`
is entirely offline: it reads saved data, uses native `/ctrl_cmd` samples for
steering sign changes/rate, and writes a new summary/report/plot without
replacing the original logs. Output directories must not already exist. Command
and wheel/yaw comparisons use receive-time alignment and cannot establish precise
actuator latency or causality. See the Control `steering_speed_evidence.md` for
current findings and the stopped preparation procedure. This command never starts
a drive, runs ROS nodes or changes parameters.

## Retained Planning stop cause

`/planning/last_safety_stop` contains the last Planning SAFETY_STOP snapshot as
String JSON and is recorded using transient-local QoS. A READY/disabled state
never overwrites this historical event; inspect its stamp_ns. Raw sensor ages
are observations, not Control watchdog decisions or proof of physical braking.

`analyze_planning_stop.py PLANNING_LOG --duration-sec 60 --output NEW_DIRECTORY`
exports the text-log ±5s window, motion-entry interval and later READY time.
It does not invent missing sensor telemetry. Reason codes require the updated
Planning process; this tool never restarts or arms it.
