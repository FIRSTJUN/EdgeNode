# LiDAR and camera object cross validation

This is a diagnostic extension using the existing PersonDetectorNode worker, existing occupied voxels and Shadow arbitration. It publishes no control or path commands. It does not use lane detection.

PersonDetectorNode keeps class_ids=[0] by default. An explicit class list selects other COCO classes, while [-1] evaluates all model classes. Existing JPEG decoding, one-worker latest-pending-frame queue, NMS and source/receipt expiry are reused. A separate output topic /perception/object_detections is used for the all-class diagnostic so existing person consumers keep their person-only contract. The current local yolo26n.pt model runs with the existing Ultralytics installation. Traffic-light/sign weights are specialized models and were not treated as general obstacle detectors.

ObjectCrossValidation subscribes to /perception/object_detections and /perception/lane_occupancy. The candidate calibration file must be explicitly supplied. The live adapter requests Camera-1 at image time from base_link at LiDAR time using map as the fixed frame. It never retries with latest TF. The optical rotation and K remain saved unverified candidates. Nonzero distortion candidates are rejected by this adapter.

The pure association function compares projected voxel centers to camera boxes. It does not create new LiDAR objects or merge/delete occupied cells. There are no qualified full extents or camera-derived metric distances. It retains MATCH_CANDIDATE, LIDAR_ONLY, CAMERA_ONLY, AMBIGUOUS and UNOBSERVED, and all correspondence identities remain unverified. Multiple overlapping camera boxes create AMBIGUOUS. No camera detections retain LIDAR_ONLY for visible voxels. No projected support retains CAMERA_ONLY for a camera detection, with observation coverage still UNKNOWN.

Both source ages must be at most 0.5s and image/scan skew at most 50ms. The adapter keeps short source-stamped detector history but uses the latest occupancy packet. Slow inference therefore produces explicit SENSOR_TIME_SKEW instead of stretching the tolerance. Source/receipt expiry, missing spatial data and TF failures yield UNOBSERVED. Publication checks the source deadline again. Matched live ego-motion TF does not compensate unqualified object motion.

Shadow Mode attaches this report only when LiDAR stamp and raw scan hash match and its deadline is current. Different/stale scans are attached as UNOBSERVED with an explicit reason. This attachment does not alter avoidance_decision or avoidance_speed_arbitration, so every existing stop and expiry check remains active.

## Recorded and live results

The 18 original paired records were processed with the unchanged LiDAR occupancy core. The detector evaluated all COCO classes with confidence 0.35 and existing NMS. Source imagery remains 640×480; 640 and 1280 below are detector input-size settings.

| Detector size | Frames | Car candidate frames | Other detector outputs | Worker median |
|---|---|---|---|---|
| 640 | 18 | 0 | none | 20.84ms |
| 1280 | 18 | 6 | airplane in 18 frames over hood/road | 70.83ms |

The airplane label is a visual misclassification case. There are no independent labelled boxes for precision/recall, nor real pedestrian/bicycle scenes in this capture. Model accuracy for those classes and generic road obstacles remains UNKNOWN. COCO class coverage does not guarantee detection of arbitrary road debris.

The near four risk cells project inside the erroneous airplane box in all 18 size-1280 records. These are MATCH_CANDIDATE only. The far two cells overlap the car candidate in six records and remain LIDAR_ONLY in twelve. At size 640 all six remain LIDAR_ONLY in all records. Empty detections never imply empty space. The hood-relative trial pixels do not establish a verified occlusion mask or ego reflection.

Live size-1280 observation measured roughly 30 received camera FPS and 6.66 distinct inferred FPS. Detector worker median was 76.60ms, and first detection output source age median 116.84ms. This worker timer includes decode, predict, conversion and NMS, rather than only neural-network execution.

The live cross validator emitted 212 reports, including 52 candidate association reports. There were 134 source-skew rejections, 10 missing-input outputs, 15 missing spatial packets and one incomplete camera header in startup. These reasons are retained in the original capture logs; current code emits named missing-packet/readiness reasons. Matching median was 0.289ms, total cross-worker median 0.330ms. No skew or expiry threshold was relaxed.

Shadow emitted 172 reports, with 132 STOP_REQUIRED and 40 INPUT_STALE. Exact-scan camera diagnostics attached on 37 reports, comprising 36 STOP_REQUIRED and one INPUT_STALE. Median LiDAR-source-to-Shadow-decision delay for that attached subset was 139.25ms. Observations differ from previous performance runs, so this is not a controlled speedup claim.

## Reproduction and artifacts

Runtime source entry points are PersonDetectorNode.main with model_path, class_ids, image_size, detections_topic and debug_topic explicitly overridden, and object_cross_validation with candidate_calibration_path. They run independently of the Planning timer. Operational bringup is not modified or restarted.

Artifacts under local_data/object_cross_validation include replay.json for size 640, size1280/replay.json, annotated frame images, detector_sensitivity.json, live1280_detections.log, live1280_cross.log, live1280_shadow.log and summary.json. map_context.png shows timestamped map/path/voxel context. Its dashed avoidance curve is earlier stationary-scene geometry and is labelled as such. No camera box is converted into a map position.

The replay uses source-time paired mounting TF and a frozen-base hypothesis because image-time map pose was not retained in those records. Live mode uses measured two-time TF. Independent landmark-based calibration, optical/distortion qualification, full extents, ray-hit identity, visibility/occlusion, dynamic prediction, road boundaries and lane-change permission remain unqualified.

Collision safety remains UNKNOWN and all outputs remain EXECUTION_NOT_AUTHORIZED.
