후속 CameraInfo 원인·투영·검출 안정성 분석: [camera_calibration_stability_review.md](camera_calibration_stability_review.md).

# 사람 검출·카메라–LiDAR 융합 SHADOW 구현 및 검증

보고일: 2026-11-10 KST. 실제 기록은 2026-11-09 KST에 수집했다.

**실제 카메라 사람 검출과 가까운 사람의 3D 대응 후보 생성은 확인했다. 카메라 교정의 독립 검증을 완료하지 못해 확정 보행자와 실제 TTC는 UNKNOWN으로 유지했다. 실제 횡단·보행자 없음 장면은 확보하지 못했다.** 기존 운영 노드·MORAI·주행 상태·신호등 인식·Localization/Planning/Control 코드를 변경하거나 재시작하지 않았다.

## 1. 사용 모델과 독립 실행 구조

- 로컬 COCO detection 모델 `/workspace/yolo26n.pt`(호스트 `/home/han/EdgeNode/yolo26n.pt`). 새 다운로드 없이 기존 파일 사용.
- SHA256: `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`.
- 설치된 Ultralytics 8.4.55, PyTorch 2.14.1+cu130. 실제 추론은 CPU, torch thread=1, conf=0.35, imgsz=640, inference_hz=8 설정이다.
- 실제 로딩에서 task=`detect`, class 0=`person` 확인. 신호등·표지판 가중치와 공유하지 않는다.
- `person_detector_node`: `/camera/image/compressed` → 독립 YOLO → `/perception/person_detections`(String JSON), `/perception/person/debug/compressed`(CompressedImage).
- `pedestrian_fusion_shadow_node`: 검출 JSON + 기존 LiDAR·TF·odometry·path → `/perception/pedestrian_fusion_diagnostics`(String JSON schema=3).
- 기본 노드명과 출력도 기존 `/pedestrian_shadow_node`, `/perception/pedestrian_diagnostics`와 분리했다. 기존 Autonomy launch에 추가하지 않았다.

검출 JSON에는 사람 박스 `box_xyxy`, confidence, class, 원본 `source_stamp_ns`, frame_id, image_size, 모델 hash/연결 상태, 추론 시간, frame/drop 수, source age를 포함한다. 실제 운영 중 신호등 출력과 별개다.

검출은 단일 worker에서 수행하고 대기 영상은 최신 1개만 유지한다. heartbeat는 별도 timer로 갱신하므로 느리거나 끝나지 않는 inference가 stale 진단을 막지 않는다. `MODEL_UNAVAILABLE`, `INFERENCE_ERROR`, `NO_DETECTIONS`, `STALE_OR_MISSING_IMAGE`를 구분한다. 모델 파일 누락·클래스 불일치는 오류 로그와 진단을 남긴다.

## 2. 실제 사람 검출 결과

현재 장면의 정답 객체 목록은 정지한 `Man1`(ID 3), `Man5`(ID 2) 2명이었다. 기록 동안 두 객체의 위치 변화와 보고 속도는 모두 0이었다. 첫 debug 이미지를 시각 확인했으며 두 사람에 각각 박스가 생겼다. 단, 전체 영상의 수동 정답 박스가 있는 benchmark는 아니다.

최종 속도 필터 포함 20초 기록(`live_final`)에서 유효 고유 검출 영상 118개를 확인했다. heartbeat의 반복 발행은 source stamp로 중복 제거했다.

| 검출 박스 수 | 고유 영상 수 |
|---|---:|
| 0 | 1 |
| 1 | 28 |
| 2 | 64 |
| 3 | 23 |
| 4 | 2 |

검출 신뢰도 범위 0.3504–0.6307, 중앙값 0.4276. 추론 시간 중앙값 27.48ms, 최대 78.71ms였다. 두 사람이 있는 정지 장면에서 0~1 박스는 누락 의심, 3~4 박스는 과검출/중복 의심 사례다. **검출 성공률 100%로 보고하지 않는다.** 모든 해당 source 영상 원문을 연속 저장한 것은 아니므로 정확한 FP/FN·precision/recall/mAP는 계산하지 않았다. 모델·작은 원거리 사람·confidence threshold·일시적 누락을 추가 평가해야 한다.

기록 예: 가까운 사람 box≈[310,179,327,230], 먼 사람 box≈[283,183,292,210]. 먼 사람은 몇 픽셀 폭에 불과해 2D와 LiDAR에서 모두 취약하다. 모델 threshold를 올려 임의로 검증 통과 처리하지 않았다.

## 3. 내부·외부 파라미터와 융합 성공 범위

실제 CameraInfo는 K, width, height, stamp가 0이었다. 그대로 투영에 사용하지 않았다.

MORAI 컨테이너에서 다음 저장 설정을 읽기 전용 발견했다.

```text
/opt/morai/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/camera.json
/opt/morai/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/SensorInfo_2020_Hyundai_Sonata.json
```

camera.json 사본은 프로젝트 `local_data/pedestrian_validation/person_fusion/morai_camera.json`에 보존했다. 저장값은 640×480, focalLengthpixel=320, principalPoint=(320,240), cameraFOV=90, lensDistortion=[0,0,0], 장착 위치=(1.85,0,0.98)m, pitch=8.55도다. 실제 image 해상도 및 TF 장착값은 일치했다. 그러나 **저장 파일의 모든 렌더링/광학 파라미터가 현재 활성값임을 독립적으로 확정한 것은 아니다.** FOV 축·principal point 적용·왜곡·광학 축 convention과 여러 거리/시야 위치에서의 정합 검증이 남는다.

`calibration.candidate.json`에 이 숫자와 파일 hash, 후보 optical 축 변환을 기록했으며 `verified=false`다. ROS body 축에서 optical(z 전방/x 우측/y 아래)로 변환하는 후보를 명시했다. Camera-1 TF를 그 자체로 optical frame이라고 가정하지 않았다. artifact와 ROS `calibration_verified`가 모두 참이어야 양성 class를 낼 수 있으며 이번에는 둘 다 false로 유지했다.

실제 융합 파이프라인:

1. 기존 검증된 `lidar_transform.py`와 PedestrianNode의 정확한 LiDAR stamp TF, 로컬 선행 `/` 정규화, PointCloud2 검사를 재사용한다.
2. 변환한 base_link 점군에서 넓은 지지 영역을 가진 near-horizontal ground plane을 RANSAC/SVD로 추정한다. 지지점 부족·과도한 기울기·작은 영역이면 `GROUND_UNKNOWN`이며 양성 class를 거부한다. 기존 고정 z=-1.3 필터는 새 융합 분기에 쓰지 않는다. 일반 경사/연석/가림 성능을 검증한 것은 아니다.
3. 지면 위 점을 기존 voxel 연결 성분 클러스터링에 공급하고 사람 크기 범위를 만족하는 후보만 사용한다.
4. 카메라 검출과 LiDAR를 buffer에서 원래 source stamp가 가까운 쌍으로 선택한다. 과거 odometry도 대응시켜, 추론 지연을 이유로 시간 허용치(0.1초)를 늘리지 않는다. 최초 점군 수신 시각을 유지한다.
5. `lookup_transform_full(camera_frame, image_time, base_link, cloud_time, map)`으로 서로 다른 두 시각의 ego 움직임을 보상한다. 최신 TF fallback은 없다.
6. 클러스터 3D box corners를 영상으로 투영해 YOLO box와 IoU로 연결한다. 다대일/일대다·후방 depth·잘못된 교정·이미지 해상도/프레임 불일치·시간 초과는 확정하지 않는다.

시간 대응 전 첫 구현의 진단 228건 중 134건은 추론 지연 때문에 `CAMERA_LIDAR_UNSYNCHRONIZED`였다. Buffer 적용 기록에서 실제 대응 시각 차이는 중앙값 22ms, 최대 62ms였다. 최종 필터 포함 기록은 중앙값 25ms, 최대 62ms로 100ms 이내였다.

**가까운 사람의 후보 대응은 생성됐지만 확정 융합은 0건이다.** 최종 진단 187건 중 174건은 `CALIBRATION_UNVERIFIED`, 2건은 초기 카메라 TF 조회 불가, 11건은 시작 시 입력 대기였다. 가까운 후보 거리 범위 13.384–13.473m, 중앙값 13.431m였다. 먼 사람은 2D 검출이 있어도 안정적인 사람 크기 LiDAR 클러스터를 얻지 못했다. 박스 크기로 거리를 만들어 채우지 않았다.

`fusion_candidates[].confirmed=false`인 위치·거리는 잠정 진단값이다. 검증된 보행자 측정으로 사용하면 안 된다. 정답 객체 정보는 recorder/분석에만 사용하고 인식·추적·TF·거리 계산 입력에는 공급하지 않았다.

## 4. 정지·이동 추적과 누락 처리

가까운 3D 후보는 실제 기록 동안 ID 1을 유지했다. 클러스터 위치는 map 좌표에서 연결하므로 ego 움직임을 그대로 객체 속도로 해석하지 않는다. 순간 누락은 최대 2초 hypothesis를 유지하고 오래된 측정·속도는 valid=false로 표시한다. 검출 누락이나 미검증 융합에서는 보행자 양성 상태와 실제 위험 판정을 유지하지 않는다.

단일 프레임 위치 차분은 정지 장면에서도 최대 약 0.40m/s의 잡음을 보였다. 새 융합 노드는 최근 최대 8개 map 위치를 시간에 대해 선형 fitting한다. 최소 4관측·0.3초 span과 residual/speed 조건을 만족해야 유효 속도다. 급격한 변화·비정상 속도·큰 residual은 불확실성 및 UNKNOWN으로 처리한다.

최종 실제 정지 후보의 유효 추정 속도는 중앙값 **0.01537m/s**, 최대 **0.08316m/s**였다. 이는 **미확정 사람 후보의 점군 추적 결과**이며 보행자 인식까지 검증됐다는 뜻은 아니다. 이동 보행자 실측 속도·방향·ID switch·군중 교차 성능은 미검증이다. 합성 테스트에서는 (1,-2)m/s 방향 fitting, 정지 jitter, 순간 누락, 불가능한 점프를 확인했다.

요청 장면별 실제 범위:

| 장면 | 결과 |
|---|---|
| 정지 보행자 1명 | 정확히 1명 장면은 미확보. 실제로는 정지 2명 장면에서 검출과 가까운 후보 추적 검증 |
| 전방 횡단 이동 보행자 1명 | 실제 기록 미확보; 합성 추적·상대 TTC 테스트만 수행 |
| 보행자 없는 장면 | 실제 기록 미확보; NO_DETECTIONS vs sensor stale는 합성 테스트로 구분 |

정지 2명 장면의 검출수 0은 “보행자 없음” 장면의 성공 사례가 아니다. 실제 원본 영상·정답을 함께 검토해야 할 누락 의심 사례다.

## 5. 상대 속도 TTC와 충돌 위험

새 융합 진단의 사람 TTC는 `tracks[].pedestrian_risk.ttc_s`다. 상대 위치·상대 속도의 일정 병진 운동이 사람 반경/불확실성/여유를 포함한 차량 직사각형에 처음 진입하는 시각을 축별 slab 교차로 계산한다. 마지막 위치 관측 이후 age도 속도로 보상한다. 정지한 ego와 경로 앞 정지 객체처럼 미래 footprint 충돌이 없으면 큰 숫자 TTC를 만들지 않고 null이다. 경로 점유는 별도로 표시한다.

정지/이동은 추정 map 속도로 구분한다. 신선한 확정 class, 충분한 속도 이력, 작은 불확실성, 유효 경로가 없거나 ego yaw rate/예측 경로 굽음이 이 단순 모델 범위를 벗어나면 UNKNOWN이다. 차량 앞 2.8m/뒤 1.5m/반폭 0.95m는 실험 모델이며 실제 footprint 검증을 대체하지 않는다.

기존 장애물 경로 기반 근사는 새 schema=3의 `legacy_obstacle_assessment`로 구분했다. 최종 출력의 `hazards`와 사람 TTC는 상대 운동 방식이며, 불확실한 전역 `risk`는 null이다. 기존 기본 pedestrian_shadow_node의 schema=2 계약은 바꾸지 않았다. 실제 기록 수집 후 추가한 출력 명칭/null 정리는 회귀 테스트로 확인했으며, 기록 파일은 당시 출력 형식을 그대로 보존한다.

합성 검증: x=10m에서 상대속도 -2m/s, 여유 반경 1m이면 TTC=3.1초; (0,5)m에서 측방 -1m/s이면 3.05초. 멀어지는 객체/정지 상대 운동/뒤쪽/이미 footprint 내부/오래된 측정/관측 age를 검증했다. 실제 기록은 교정 미검증으로 **전부 UNKNOWN**, 확정된 실제 TTC 결과는 없다. 자동 제동·회피 근거로 쓰지 않았다.

## 6. 수정 파일과 새 출력

추가:

- `edgenode_perception/person_detector_node.py`
- `edgenode_perception/person_fusion.py`
- `edgenode_perception/pedestrian_fusion_node.py`
- `config/person_detector.yaml`, `config/pedestrian_fusion.yaml`
- `test/test_person_fusion.py`, `test/test_person_nodes.py`
- 이 보고서

수정:

- `pedestrian_node.py`: 기존 동작을 기본값으로 보존하면서 확장 hook와 별도 기본 노드명/진단 토픽 인자를 제공.
- `setup.py`: 독립 검출·융합 실행 파일 추가.
- `tools/perception/inspect_pedestrian_inputs.py`: 사람 검출/debug 토픽과 이미지를 함께 기록.
- 기존 보고서의 후속 링크.

기본 새 토픽:

- `/perception/person_detections`: String JSON, 박스·confidence·원본 stamp·추론/모델/신선도.
- `/perception/person/debug/compressed`: 박스가 표시된 영상.
- `/perception/pedestrian_fusion_diagnostics`: String JSON schema=3, 원시/유효 입력 수·pairing 상태·정확한 대응 stamp 차이·교정/TF 오류·ground plane·미확정 후보·track/상대 위치/속도·사람 TTC/UNKNOWN.

검증 실행에서는 모두 `/perception/person_validation/...`, `/perception/pedestrian_fusion_validation/...`로 별도 지정했다. 기존 신호등 노드/토픽과 운영 보행자 진단을 대체하지 않았다.

## 7. 테스트·빌드·실제 기록 및 제한

최종 테스트/빌드 숫자는 아래 최종 기록을 참조한다. 네 ROS 패키지 및 수집기의 기존 회귀를 포함하며 `ROS_DOMAIN_ID=173`, `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`로 실행했다. 기존 pytest launch-testing hook 불일치를 회피한 조건이다.

실제 기록 루트:

```text
local_data/pedestrian_validation/person_fusion/
  morai_camera.json
  calibration.candidate.json          # verified=false 유지
  analysis.json
  live_current/                      # 25초, 최초 비동기 시간 불일치 분석
  live_buffered/                     # 20초, 시간 대응 버퍼 검증
  live_final/                        # 20초, 관측 창 속도 필터 포함 검증
```

각 폴더에 summary.json, events.jsonl, 첫 카메라/박스 영상 PNG, 첫 LiDAR raw bytes/metadata NPZ가 있다. 연속 raw rosbag은 아니므로 모든 오검출 영상이나 moving scenario를 재생할 수 있는 기록은 아니다. 고유 영상의 검출수 분포는 JSON source stamp로 중복 제거했다.

마지막 제한 실행 종료 출력에서 ROS subscription take_message의 `RuntimeError: Unable to convert call argument to Python object`가 1회 보였다. 관측된 20초의 진단 기록은 보존됐으나 장기 안정성을 입증한 것은 아니다. 종료 경합인지 살아 있는 context의 메시지 문제인지는 현장 재현을 확정하지 못했다. 종료된 ROS context에서의 RuntimeError만 정리하고, 활성 context 오류는 `ROS_EXECUTOR_FAILED` 로그 후 그대로 실패하도록 개선·테스트했다. 이를 임의 재시작이나 오류 무시로 숨기지 않았다.

새 worker는 pending frame을 덮어쓰므로 dropped_pending_frames는 의도적 rate 제한/최신 frame 선택을 포함한다. 이를 인식 미검출 횟수와 혼동하면 안 된다. 실제 장기 센서 중단, 추론 장애, 시뮬레이터 reset, 다중 보행자 교차, 경사·가림·원거리 sparse cloud, 실제 움직이는 보행자, 카메라 교정, 실제 TTC 성능은 추가 검증이 필요하다.

## 8. 실제 진단 실행 방법

기존 운영 노드/MORAI를 재시작하지 않는다. 컨테이너 `edgenode-autonomous-1`의 서로 다른 터미널에서 다음 환경을 적용한다. 아래 새 노드가 이미 실행 중이면 중복 실행하지 않는다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-person-fusion-install/setup.bash
ros2 node list --no-daemon
```

첫 번째 터미널: 독립 COCO 사람 검출. 기존 로컬 모델 파일만 사용한다.

```bash
ros2 run edgenode_perception person_detector_node --ros-args \
  --params-file /workspace/ros2_ws/src/edgenode_perception/config/person_detector.yaml
```

두 번째 터미널: 미검증 후보 진단. 현재 후보 artifact는 verified=false이며 플래그를 강제로 켜면 안 된다.

```bash
ros2 run edgenode_perception pedestrian_fusion_shadow_node --ros-args \
  --params-file /workspace/ros2_ws/src/edgenode_perception/config/pedestrian_fusion.yaml \
  -p camera_calibration_path:=/workspace/local_data/pedestrian_validation/person_fusion/calibration.candidate.json
```

세 번째 터미널:

```bash
ros2 topic echo /perception/person_detections --field data
ros2 topic echo /perception/pedestrian_fusion_diagnostics --field data
# 다른 터미널에서 새 폴더로 실제 scene 기록
python3 /workspace/tools/perception/inspect_pedestrian_inputs.py --duration 30 \
  --diagnostics-topic /perception/pedestrian_fusion_diagnostics \
  --output /workspace/local_data/pedestrian_validation/person_fusion/user_scene_01 --samples
```

정지/횡단/없음 장면은 차량 주행을 켜지 않고 사용자가 MORAI에서 준비한 뒤 각기 다른 폴더로 기록한다. 본 작업에서는 시뮬레이터 객체나 센서 설정을 변경하지 않았다. 검증된 calibration artifact에는 올바른 image/frame/내참수·distortion·optical 축 변환과 재현 가능한 정합 증거가 필요하다. 현재 파일의 false를 숫자만 맞춰 true로 바꾸는 것은 검증이 아니다.

새 빌드는 컨테이너 `/tmp/edgenode-person-fusion-{build,install,log}`에 분리했다. 컨테이너 교체 시 사라질 수 있다. 운영 install에 덮어쓰지 않았으며 자동 launch/제어 연결도 추가하지 않았다. SHADOW_ONLY, actuation_enabled=false, 기존 Pure Pursuit·PID·코너 감속·조향 제한 0.7·Watchdog·2m 경로 이탈 제한·신호등 기능은 유지했다.

참고한 공식 문서: [Ultralytics YOLO26](https://docs.ultralytics.com/models/yolo26), [COCO person class 선택](https://docs.ultralytics.com/guides/object-cropping), [ROS REP-103 optical 축](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst), [MORAI 센서/설정 JSON](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/sensors). 실제 모델·설정·성능 수치는 연결 환경과 저장 기록에서 확인한 값이다.

## 최종 검증 기록

- 전체 회귀: **871 passed, 4 skipped, 511 subtests passed**, 14.42초. 기존 Matplotlib Axes3D 경고 1개.
- Perception 분리 colcon build: **성공, 1 package finished**. 최신 출력 계약 정리 포함 재빌드 완료.
- `git diff --check`, Python 문법 검사: 통과.
- 실제 센서 데이터로 카메라 검출·버퍼링·3D 후보·속도 필터를 확인한 결과와, 합성 데이터의 교정 확정·moving·TTC 테스트를 구분했다.
- 마지막 ROS 메시지 변환 RuntimeError의 활성/종료 context 처리는 mock 회귀로 확인했다. 해당 저수준 오류의 현장 원인·장기 재현성은 미검증으로 남긴다.
- 새 임시 검증 노드는 종료됐고 기존 Localization/Planning/Control/pedestrian 노드는 실행 중이다. 이번 작업에서는 이들을 재시작하지 않았다. 모델은 내려받지 않았고, simulator·운영 노드 재시작·주행 활성화·실제 감속/정지/회피 연결은 수행하지 않았다.
