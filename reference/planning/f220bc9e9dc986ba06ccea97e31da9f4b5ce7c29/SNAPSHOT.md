# Planning reference snapshot

- Fixed commit: `f220bc9e9dc986ba06ccea97e31da9f4b5ce7c29`
- Source: `origin/planning`
- Snapshot: the complete Git tree is under `source/`.
- Verification: all 154 blob entries match `git archive` for the fixed commit.
- Build policy: this directory is reference-only and contains `COLCON_IGNORE`.
- Update policy: later Planning pushes require a new snapshot and comparison;
  this snapshot is immutable.

## External runtime assets

- Git submodule dependency: `ros2_ws/src/MORAI-ROS2_morai_msgs`
  (`https://github.com/MORAI-Autonomous/MORAI-ROS2_morai_msgs.git`) is pinned
  by Planning to gitlink commit `c84d648638510d28b691b959b03502009f4e2070`.
  The parent commit stores only this pointer. Its 88 blob entries are preserved
  separately under `dependencies/MORAI-ROS2_morai_msgs/source/`, verified
  against `git archive` at that commit, and are not executed.

- Required school-zone weights:
  `/workspace/runs/school_zone/school_zone_v1/weights/best.pt`
  (not present on 2026-12-15; to be supplied separately by Hansung).
- Required Python runtime: `ultralytics` (not installed on 2026-12-15).
- The school-zone exit file requires MGeo `link_set.json` SHA-256
  `5a320108492b383077aa0343af3a02e75e0e39af839fce99904aabccdf8e5566`.
  The current `/workspace/local_data/kcity_mgeo/link_set.json` SHA-256 is
  `0b298ba3066e9050cef841c2e080af529094f06018a5acfef167e6b5a8fbeef8`.
- The Git-tracked `models/sign_cone_v3/best.pt` belongs to another detector
  and must not substitute for the missing school-zone weights.

No external asset was downloaded, generated, or substituted.
