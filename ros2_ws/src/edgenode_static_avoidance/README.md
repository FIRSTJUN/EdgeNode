# Independent Phase B static avoidance

This package does not inherit from or replace the Phase A Planning node. Its
pure generator accepts MGeo lane-pair geometry, static LiDAR footprints, a
drivable area and the unmodified Phase A nominal speed recommendation. It
returns one complete entry/pass/return candidate or no candidate. It owns no
HOLD, WAIT, BLOCKED, lease, proof, stop or recovery-speed state.

The design follows the source-level separation used by Autoware Universe's
`StaticObstacleAvoidanceModule`, `ShiftLineGenerator` and `PathShifter`:

- filter targets by collision with the reference driving corridor;
- express entry, constant offset and return as ordered shift lines;
- generate a smooth shifted reference path and keep it through completion;
- couple transition distance to speed and lateral-acceleration limits.

Every candidate is checked with the unchanged Phase A MORAI Sonata full-body
envelope, including front/rear extent and continuous segment sweep. The whole
sweep must be covered by the supplied verified road surface and remain
separate from every current LiDAR footprint. A centerline-only buffer is not
accepted as vehicle clearance.

References inspected on 2026-12-05:

- https://github.com/autowarefoundation/autoware_universe/tree/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module
- https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/src/shift_line_generator.cpp
- https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/src/utils/path_shifter/path_shifter.cpp

No Autoware implementation is copied. The Last implementation uses a compact
quintic lateral blend over the existing MGeo original/adjacent correspondence.
Autoware's approval waits, yield maneuver and inserted stop points are not used.
