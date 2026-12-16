# Control feature integration checkpoints

This document records offline recovery points for the preserved `control`
stack. No entry below claims a MORAI driving result.

| Stage | Commit | Function | Offline evidence | Recovery point |
|---|---|---|---|---|
| 1 | `e229acf9424a7409992991290630fd3f9fbc7ce1` | Shared Camera-4 pedestrian deceleration, hold and pedestrian-only release | focused build/tests passed | `1caad7a09317da4ff25d9bb35be60a1591e1c19f` |
| 2 | `e1d56d57c8fd870d742a109027839023d879feb5` | One native-AI 10 km/h K7 with repeat-safe scenario state machine | 2 focused tests passed | `e229acf9424a7409992991290630fd3f9fbc7ce1` |
| 3 | `2733a20e570fd11e6002759c3eb39c60224f43bd` | Independent D overtaking, A/B/D ownership and A handoff | 4-package build and 17 focused tests passed | `e1d56d57c8fd870d742a109027839023d879feb5` |
| 4 | `6eb1439be1111d9a104249326991c044293fd733` | Shared traffic-light YOLO, reviewed stop-line gate and selected-plan cap | 4-package build and 5 focused tests passed | `2733a20e570fd11e6002759c3eb39c60224f43bd` |
| 5 | `07fef2a9a4dcd2173315e60442fcca1816ddf607` | Full A/B/D ownership and construction/school/pedestrian/signal minimum-speed arbitration | 13-package consolidated build and 2 focused tests passed | `6eb1439be1111d9a104249326991c044293fd733` |
| Diagnostics | `16819b1dfcc610e720def0607e5a3d1b3f9f1112` | Opt-in 10 s pre-event/5 s post-event sensor, stage, control and resource trace | 3-package build and 3 focused tests passed | `07fef2a9a4dcd2173315e60442fcca1816ddf607` |

All new driving features default to OFF. A/B/D share the existing behavior
selector, while construction, school-zone, pedestrian and traffic-light logic
can only lower the selected plan's target speed. The existing Control node is
the sole `/ctrl_cmd` publisher.

## Scenario geometry

- Native-AI K7 start: `(202.2847373503622, 1541.3342606261056, -0.109151926579554)`, yaw `-89.97799 deg`
- Segment end: `(202.717699943814, 1394.3417433881423, -0.1228329792328216)`, yaw `-89.81725 deg`
- Route station: `1668.0 m` through `1815.0 m` (`147.0 m`)
- Ego trigger window: `65 m` through `95 m` before the start
- Independent disable: `KCITY_DISABLE_OVERTAKE_VEHICLE=1`

## Asset provenance

Tracked weights:

- `models/sign_cone_v3/best.pt`: SHA-256 `f8ef294d1c91c6bc0d6482c0395f1ddc80110bd4ac8bef9d2853f6c497068bf4`
- `runs/school_zone/school_zone_v1/weights/best.pt`: SHA-256 `417742bd94f34b00e4b1b11fc57b1e1d23d46d220613096fb19f86d7381bee60`
- `models/traffic_light_left_turn/train_v1/weights/best.pt`: SHA-256 `3948e9e0d58f4d5fa717b95bb7f472aed7c2b6636baa96e5407eeca78e6008b8`

External runtime assets:

- `/workspace/yolo26n.pt`: SHA-256 `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`
- `/workspace/local_data/kcity_mgeo/link_set.json`: SHA-256 `0b298ba3066e9050cef841c2e080af529094f06018a5acfef167e6b5a8fbeef8`
- `/workspace/local_data/kcity_hdmap/C1_TRAFFICLIGHT.shp`: SHA-256 `a41a9a9a2c63ec8fcb67c9bcae7b679f541dfd9e9d6b4b0d0b453154e33d2c55`
- `/workspace/local_data/venvs/combined`: existing CUDA/Ultralytics Python environment
- `/tmp/edgenode_morai_grpc`: scenario gRPC Python runtime supplied outside Git

Actual scenario restoration, traffic-light visibility, dynamic pass/return and
closed-loop driving remain user-run MORAI checks.

## Final offline overlay

`/tmp/edgenode_control_final_20261216/install/setup.bash` contains the current
13-package control stack plus the diagnostics update. The installed recognition
entry point uses system Python, so launches with camera models must prepend
`/workspace/local_data/venvs/combined/lib/python3.10/site-packages` to
`PYTHONPATH`. No ROS Launch or MORAI driving was run during these checks.
