# Scenario module inventory

## 1. School zone (planned first; integration paused)

- `school_zone_yolo_node.py`: compressed camera input -> stable sign event.
- `school_zone_road_node.py`: compressed camera input -> stable RED/GRAY road state.
- `school_zone_manager.py`: sign/road state machine and confirmed-exit service.
- `school_zone_limit.py`: `min(base target, 30 km/h)` latched speed bound.
- `school_zone_exit.py` + `kcity_school_exit.yaml`: reviewed route-crossing
  evidence before exit confirmation.

Inputs: `/camera/image/compressed`, selected `BehaviorPlan`, localization,
current link, and MORAI ego speed. Outputs: school-zone state/diagnostics and a
speed-capped `BehaviorPlan`. The unfinished integration is preserved separately
in a stash and is not part of this committed snapshot.

## 2. Traffic lights (reference-only)

Recognition: `traffic_light_detector.py`, `signal_lamps.py`.
Planning: `traffic_light_candidates.py`, `traffic_light_gate.py`,
`signal_fusion.py`, `signal_control.py`, and map association helpers.

## 3. Speed-limit signs (reference-only)

Recognition: `sign_cone_yolo_live.py`.
Planning: `speed_sign_limit.py` plus camera-baseline launch parameters.

## 4. Remaining scenarios (reference-only)

Crosswalk correction, route/stop-line fallbacks, map signal coverage, obstacle
fusion, and camera diagnostics remain only in the pinned snapshot. None are
launched or imported from the current `control` worktree.
