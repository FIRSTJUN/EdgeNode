# MORAI K-City signal and route validation

## Scope

The test stack uses ROS 2 Humble, MORAI K-City, the 2020 Hyundai Sonata, and the five-class YOLO weights. The classes are `left_red`, `green`, `left_green`, `red`, and `yellow`. Dijkstra uses the existing route waypoints and directed links. Planning uses the existing corner speed profile and a 20 km/h target limit. Both profiles start with `enable_drive=false`.

| Profile | K-City approach | Recorded result |
|---|---|---|
| `left_right.planning.yaml` | Start on `A219BS010086`. Straight `B219BS010021`, left `B219BS010020` and right `B219BS010026`. | One uninterrupted completion and a pedestrian-hold test. The later 621.95-second repetition produced two completions and a conservative re-stop in the left approach when the overhead head left the image. |
| `alt_b140.planning.yaml` | Start on `A219BS010395` toward `A219BS010656` through `B219BS010140`. | Red stop about 5.19 m before the line, green restart and crossing, with the original camera pitch. |

The right-turn permission in the first profile is a scoped MORAI test. It requires a complete stop, fresh camera evidence and a continuously empty simulator scene from `/object_status`. A pedestrian preserves the brake. Camera detections provide signal evidence. MORAI signal-status messages were used for validation. The configuration is specific to the reviewed ordered route and does not authorize unreviewed reroutes.

At B140 the straight-entry rule applies a short, distance-bounded continuation to an already moving vehicle with fresh confirmed green when the same overhead head is clipped at the image edge. A visible full red head or an unrelated head inhibits continuation. The K-City endurance re-stop remains open on the left approach. Yellow policy has regression coverage.

## Private and generated inputs

Obtain the exact weights from the team member who owns the trained artifact. Store the weights at `models/traffic_light_left_turn/train_v1/weights/best.pt` relative to the repository root. The SHA-256 is `3948e9e0d58f4d5fa717b95bb7f472aed7c2b6636baa96e5407eeca78e6008b8`. The model and its training datasets are external artifacts.

Obtain the corresponding NGII K-City node/link survey in WGS 84 / UTM zone 52N, with ellipsoid heights, from the team's authorized source. From the repository root, convert it with the existing tool:

```sh
python3 tools/map_conversion/convert_ngii.py --input /path/to/HDMap_UTM52N --output local_data/kcity_mgeo
sha256sum local_data/kcity_mgeo/{link_set,node_set}.json
```

Expected digests:

```text
5a320108492b383077aa0343af3a02e75e0e39af839fce99904aabccdf8e5566  local_data/kcity_mgeo/link_set.json
9bfbd901c59ad1084ef05d9c9d33faeed1995ad7c1422e0c0511548bdf35de66  local_data/kcity_mgeo/node_set.json
```

Route hashes depend on these exact coordinates. Use the recorded local origin `302459.942, 4122635.537`. See [NGII conversion](../../../../tools/map_conversion/README.md) for CRS and topology checks. Raw maps, weights, datasets, screenshots, telemetry, virtual environments and build output are kept outside Git.

## Build and start

Mount the repository at `/workspace` and use ROS 2 Humble. For the Compose GUI environment, provide the host's `DISPLAY` and `XAUTHORITY`. Initialize the pinned message submodule. Install Ultralytics and PyTorch in the Python environment that will run the YOLO node. The detector uses the local checkpoint path in `detector.yaml`.

```sh
git submodule update --init --recursive
source /opt/ros/humble/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash

cfg=/workspace/ros2_ws/src/edgenode_planning/config/morai_kcity
```

With that environment sourced in each terminal, use the corresponding commands:

```sh
ros2 run edgenode_localization localization_node --ros-args --params-file "$cfg/localization.yaml"
ros2 run edgenode_control control_node --ros-args --params-file "$cfg/control.yaml"
ros2 run edgenode_perception traffic_light_detector --ros-args --params-file "$cfg/detector.yaml"
ros2 run edgenode_planning planning_node --ros-args --params-file "$cfg/left_right.planning.yaml"
ros2 run edgenode_planning route_editor_node
```

For B140, select `alt_b140.planning.yaml` at Planning startup. The matching Route Editor files are `local_data/kcity_routes/kcity_left_right_test.yaml` and `local_data/kcity_routes/kcity_alt_b140.yaml`. Set the Route Editor's `route_name`, then call `/route_editor/load` to show the preview in the K-City RViz configuration.

With MORAI in K-City and the camera at the original 8.55° pitch, verify the live waypoint route, signal gate and Control publisher before arming. Inspect `/perception/traffic_light/detections`, `/planning/traffic_light_gate`, `/planning/target_speed` and `/ctrl_cmd`. Return `enable_drive` to false at the end of the test.

Regression tests run in a ROS domain isolated from the live simulator:

```sh
ROS_DOMAIN_ID=146 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest src/edgenode_planning/test -q -p no:cacheprovider
```
