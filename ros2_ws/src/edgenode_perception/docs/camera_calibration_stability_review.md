후속 실제 장면·수동 라벨·검증 근거 차단 보고: [morai_scene_validation_report.md](morai_scene_validation_report.md).

# 카메라 교정·LiDAR 정합·검출 안정성 검증

2026-11-10 KST. **CameraInfo는 수신된다. 문제는 MORAI 네이티브 발행 코드가 frame_id만 설정한 미보정 메시지를 보내는 것이다.** 저장 설정을 임의 값으로 대체하거나 교정 완료로 승인하지 않았다. 정지 장면의 투영/중복 검출을 분석했으며, 이동·보행자 없음 장면과 실제 TTC는 미검증이다.

## 1. CameraInfo 수신 문제 원인

10초 BEST_EFFORT/VOLATILE 구독으로 `/camera/image/compressed/info` **299건**을 수신했다. publisher는 `/MoraiSimNode` 1개, QoS는 BEST_EFFORT/VOLATILE이다. 모든 메시지는 frame_id=`Camera-1`, width=height=0, stamp=0, K/D/R/P 무효였다. 따라서 “수신 0건”과 “유효한 교정 0건”을 구분해야 한다. 이번 조사에서 미수신은 재현되지 않았다. 과거 특정 구독자의 미수신 원인까지 확정한 것은 아니다.

별도 8초 원본 수집에서도 CameraInfo 241건을 받았고 241건 모두 교정값이 무효였다. 마지막 12초 관측은 CameraInfo 361건 수신, 새 융합 노드의 마지막 자체 누적 카운터는 `camera_info_received_count=363`, `camera_info_numeric_valid=false`였다. 수집기와 노드의 시작 시점 차이 때문에 두 수신 카운터는 다를 수 있다.

정확한 발행 구현도 읽기 전용 확인했다.

- MORAI Simulator `R1.260701.H3_Linux`의 `Assembly-CSharp.dll`을 `/tmp` 사본으로 분석했다. 원본 파일을 수정/실행하지 않았다.
- 네이티브 ROS2 `CCamera`의 CameraInfo 작성 메서드 2개(RVA `0x9a1958`, `0x9a30c4`)는 기본 `sensor_msgs.msg.CameraInfo`를 생성하고 `Header.Frame_id`만 센서 설정에서 복사해 `WriteMessage`로 전송한다.
- width/height, K/D/R/P, header stamp 대입이 없어 실제 수신한 기본 0 값과 일치한다.
- 별도의 gRPC `Ros2CameraInfoPublisher`에는 intrinsic/projection 설정 코드가 있으나 현재 네이티브 ROS2 작성 경로와 다르다. 다른 경로의 구현을 현재 publisher가 수행한다고 가정하지 않았다.
- 분석 바이너리 SHA256: `3aa116493a0f621a9dd3792f0b4faaaa85bf592bf8474f6f15347c4b8cf3ee6f`.

이 빌드에서는 구독 QoS나 토픽 이름을 바꾸어도 빈 메시지에 교정값이 생기지 않는다. 네이티브 발행 측에서 **실제 렌더링 파라미터와 이미지 stamp를 채우는 수정** 또는 독립적으로 검증한 calibration 자료가 필요하다. 이 작업에서는 MORAI를 패치하거나 transport/센서를 변경·재시작하지 않았다.

근거 파일: `local_data/pedestrian_validation/calibration_review/native_camera_info_evidence.txt`, `live_baseline/{summary.json,events.jsonl}`.

## 2. 카메라 파라미터 검증 범위

최신 MORAI 저장 camera.json을 읽기 전용 복사했다. SHA256은 이전 후보 작성 때와 같은 `89076557163f6497f8d2f29e7986aa1dafc97934ae83ab55f1aedcb8ce20f294`다.

| 항목 | 저장 설정/실제 확인 |
|---|---|
| 해상도 | 640×480. 실제 디코딩 영상과 일치 |
| cameraFOV | 저장값 90도. 현재 renderer의 FOV 축/적용 상태 독립 확인은 미완료 |
| focalLengthpixel | 저장값 320px |
| principalPoint | 저장값 (320,240)px |
| lensDistortion | 저장값 [0,0,0] |
| base_link→Camera-1 | 실제 TF (1.850000024,0,0.980000019)m, pitch 약 8.55도 |
| base_link→lidar | 실제 TF (1.190000057,0,1.110000014)m, identity |
| CameraInfo로 얻은 유효 교정 | 없음 |

위 focal은 수평 FOV 90도와 수학적으로 일치하지만, 저장 숫자만으로 현재 renderer의 전체 optical 모델을 승인하지 않았다. 실제값을 확인하지 않고 K를 생성하거나 CameraInfo를 재발행하지 않았다. 기존 `calibration.candidate.json`의 숫자와 `verified=false`, ROS `calibration_verified=false`를 그대로 유지했다.

TF의 Camera-1은 body 형태의 장착 프레임으로 다루고, 후보 optical 축 변환은 `x_opt=-y_cam`, `y_opt=-z_cam`, `z_opt=x_cam`을 명시했다. TF를 optical로 곧바로 사용하거나 축 변환을 두 번 적용하지 않았다. 이는 현재 투영에 부합하는 규약 후보이며, 여러 시야·거리에서 독립 검증할 항목으로 남는다.

## 3. 카메라–LiDAR 정합 시각화와 거리

원본 compressed bytes와 PointCloud2 bytes/field/layout 및 **정수 나노초 stamp**를 제한 수집했다. 오프라인 도구는 원래 LiDAR 시각의 base_link 변환과 image/cloud 서로 다른 시각의 `lookup_transform_full(..., fixed_frame=map)`을 사용한다. ROS에 TF/센서/제어 메시지를 재생 발행하지 않는다.

37개 실제 저장 영상 중 33쌍은 정해진 시간 제한과 TF 조건을 만족해 투영했다. 3쌍은 100ms 초과로 거부했고, 1쌍은 기록 시작 이전 TF가 필요해 거부했다. 최신 TF로 대체하거나 시각을 반올림해 통과시키지 않았다.

시각화 산출물(프로젝트 루트 기준):

- `local_data/pedestrian_validation/calibration_review/review_final/projection_full_01.png`: 전체 점군의 깊이별 색상 투영.
- `.../projection_people_01.png`: 지면 위 점군, YOLO box(녹색), LiDAR cluster box(주황색).
- `.../projection_zoom_01.png`: 두 보행자 영역 확대.
- `_02`, `_03`도 별도 원본 쌍에서 생성했다. 모든 그림에 **UNVERIFIED CALIBRATION CANDIDATE**를 표시했다.

가까운 사람의 torso/head 점과 박스가 겹친다. 먼 사람의 박스에도 소수의 점이 있지만, 박스 안에는 약 25m의 후보뿐 아니라 더 먼 배경 반환점도 섞인다. 픽셀 내부의 점이라는 사실만으로 같은 물체라고 확정하지 않는다. 가까운 cluster의 하체가 드문 점군으로 덜 관측되어 cluster box와 사람 전체 box가 동일하지 않으며, 먼 사람은 안정적인 크기의 3D cluster를 얻지 못했다.

실제 가까운 후보의 planar range 예는 13.42885m였다. 오프라인 참고 비교에서 MORAI root를 map 좌표라고 가정한 anchor range는 13.44259m, 차이는 -0.01374m였다. 전체 참고 차이 중앙값은 약 -0.0121m지만 **이를 실제 거리 정확도 1.2cm라고 보고하면 안 된다.** root와 관측 cluster centroid는 같은 기준점이 아니고 이 예의 XY 중심 차이는 약 0.317m다. ObjectInfo 좌표와 공통 측정 기준점도 독립 확인되지 않았다. 도구는 `valid_accuracy_metric=false`와 `UNVERIFIED_NO_COMMON_REFERENCE_POINT_LABELS`를 기록한다.

결론은 **현재 정지 장면의 국소적 투영 대응은 시각 확인했으나 전체 교정·절대 거리 오차 검증은 미완료**다. 교정 플래그와 보행자 확정은 켜지 않았다.

## 4. 기존 118개 결과의 검출 변동 원인

기존 118개는 원본 이미지 118장이 모두 보존된 dataset이 아니라, source stamp로 구분한 **검출 JSON 118개**였다. 원본 영상은 첫 sample만 있었으므로 그 118장에 대해 모델을 다시 실행하거나 confidence<0.35의 결과를 복구할 수 없다. 기존 로그에서 중복/높은 confidence 필터를 비교했고, 새로 저장한 원본 37장에는 동일 모델을 conf=0.20으로 재실행해 낮은 threshold도 비교했다.

실제 로컬 YOLO26n 모델은 `end2end=true`였다. 설치된 Ultralytics 8.4.55의 postprocess는 이 경우 confidence/class 필터 후 반환하며 일반 IoU NMS를 건너뛴다. 기존 3~4박스의 상당수는 다른 물체가 아니라 같은 사람에 IoU가 큰 중복 박스였다. 이를 framework 오작동이라고 단정하지 않고 이 프로젝트의 추가 중복 억제 요구로 처리했다.

기존 118개 중 33개에 IoU>0.5 중복이 있었고 박스 35개를 억제할 수 있었다.

| confidence | 추가 person NMS IoU | 0박스 | 1박스 | 2박스 | 3박스 | 4박스 |
|---:|---:|---:|---:|---:|---:|---:|
| .35 | 비활성 | 1 | 28 | 64 | 23 | 2 |
| .35 | .5 | 1 | 36 | 81 | 0 | 0 |
| .40 | .5 | 8 | 66 | 44 | 0 | 0 |
| .45 | .5 | 39 | 73 | 6 | 0 | 0 |
| .50 | .5 | 88 | 30 | 0 | 0 | 0 |

따라서 과거 “64개에서 사람 2명 검출”은 엄밀하게는 **2박스 64개**였다. 그중 8개는 동일 사람의 겹치는 박스 2개가 1개로 줄어든다. 별도 identity/정답 확인 없이 정확히 두 사람을 맞혔다고 해석할 수 없다.

추가 IoU=.3/.5/.7은 이 정지 장면에서 같은 억제 결과였다. 이후에도 1박스 36개·0박스 1개가 남으므로 NMS가 누락을 해결한 것은 아니다. confidence를 높이면 관측 손실이 더 커졌다. 원래 누락된 각 프레임의 정확한 원인은 원본/낮은 score가 없어 완전히 재현하지 못했다.

새 원본 37장 비교:

- conf=.35/NMS 비활성: 1박스 5장, 2박스 25장, 3박스 5장, 4박스 2장.
- conf=.35/NMS=.5: 1박스 8장, 2박스 29장.
- conf=.25/NMS=.5: 2박스 37장. **단일 정지 장면의 개수 안정성 결과이며 정확도/재현율 100%가 아니다.** 부재·이동·배경 오검출을 평가하지 않아 기본 confidence를 .25로 바꾸지 않았다.

NMS 후 연결된 박스의 연속 영상 IoU 중앙값은 기존 로그 약 .971, 중심 이동 중앙값 약 .195px였다. 매칭된 박스 자체는 비교적 안정적이지만 관측이 사라지는 문제가 남는다. 이 수치는 2D association 기반의 시간적 일관성이지 라벨 기반 위치 정확도가 아니다.

새 기본값은 confidence=.35 유지 + 명시적 person NMS IoU=.5다. `raw_detections`, `suppressed_duplicates`(원본 index/남긴 index/IoU), `post_nms_iou`, `confidence_threshold`, `model_end2end`를 기록한다. 0으로 추가 NMS를 끌 수 있다. 다중 보행자가 겹치는 경우 진짜 두 사람을 합칠 위험은 별도로 검증해야 한다. 신호등 모델/NMS 설정은 변경하지 않았다.

## 5. 실제 정지·이동·부재 추적

최종 새 노드를 기존 운영 노드와 다른 이름/토픽으로 제한 실행했다. 12초 기록의 고유 검출 영상은 75개였다. 원본 출력은 1/2/3/4박스가 각각 24/36/14/1개였고, 추가 NMS 후 1/2박스가 각각 27/48개였다. 중복 19박스를 억제했다.

실제 정답 목록은 계속 정지 보행자 2명, 보고 속도 0이었다. 가까운 후보는 ID 1을 유지했고 유효 후보 속도 중앙값 0.01897m/s, 최대 0.06671m/s였다. 이 값은 미확정 LiDAR 후보 추적값이다. 원거리 보행자는 3D 연결이 부족하다. 검출 누락·큰 IoU 중복·불확실한 track은 보행자 확정으로 승격하지 않는다.

| 장면 | 실제 검증 상태 |
|---|---|
| 정지 보행자 | 정지 2명 장면의 검출/가까운 후보 ID·속도·거리 기록 확보 |
| 이동·횡단 보행자 | 이번 실측 자료 없음. 기존 합성 추적 테스트만 통과 |
| 보행자 없는 상황 | 이번 실측 자료 없음. 실제 0박스 출력은 부재 장면 정답이 아님 |

라벨 없는 상태에서 precision/recall/mAP를 생성하지 않았다. 분석 JSON의 precision/recall은 null이다.

## 6. TTC 검증

기존 상대 위치/상대 속도·차량 확장 footprint, 경로 교차 및 관측 age 보상 로직을 유지했다. 합성 TTC·정지/움직임·관측 지연·회전/경로 불확실성 회귀는 유지 통과했다. 이번에도 실측 교정/이동·교차/충돌 기준 시간이 없어 **실제 TTC는 UNKNOWN/null**이다. 기존 경로 기반 참고 계산을 실제 상대 TTC 정확도라고 보고하지 않았다.

최종 실제 융합 진단 120건 전부 UNKNOWN, `actuation_enabled=false`였다. 111건은 CALIBRATION_UNVERIFIED, 9건은 초기 입력 대기였다. 강제로 calibration을 승인하거나 기본 제동 능력을 넣지 않았다.

## 7. 수정 파일·테스트·빌드

수정:

- `edgenode_perception/person_detector_node.py`: 추가 person NMS, raw/억제 근거 출력.
- `edgenode_perception/pedestrian_fusion_node.py`: CameraInfo 수신 횟수와 수치 유효성 분리.
- `config/person_detector.yaml`: post_nms_iou=.5 명시, confidence=.35 유지.
- `test/test_person_nodes.py`: 새 모델 출력/CameraInfo 진단 테스트.
- `tools/perception/inspect_pedestrian_inputs.py`: 제한된 원본 이미지/점군 보존, 정수 ns stamp.

추가:

- `edgenode_perception/person_postprocess.py`, `test/test_person_postprocess.py`.
- `tools/perception/review_person_calibration.py`, `tools/perception/test_review_person_calibration.py`.
- 이 보고서, 이전 보고서의 후속 링크.

전체 회귀: **881 passed, 4 skipped, 511 subtests passed**, 14.30초. 기존 Matplotlib Axes3D 경고 1개. `ROS_DOMAIN_ID=173`, `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 및 네 패키지 source PYTHONPATH로 수행했다. 기존 launch-testing/pytest hook 문제를 회피한 조건이다.

Perception colcon build 성공(1 package finished). 운영 install과 분리한 컨테이너 `/tmp/edgenode-calibration-review-{build,install,log}` 사용. 문법/공백 검사 결과는 아래 최종 기록에 기재한다. 기존 Localization/Planning/Control·Pure Pursuit/PID·조향 제한·안전장치·신호등은 수정하지 않았다. 운영 노드와 MORAI를 재시작하거나 주행/감속/정지/회피를 켜지 않았다.

## 8. 남은 문제와 다음 단계

1. MORAI 네이티브 CameraInfo 작성 경로의 실제 파라미터/stamp 채움 문제를 공급자에 전달하거나, 독립 검증한 calibration artifact를 마련해야 한다. 현재 소스·센서·네트워크 설정은 변경하지 않았다.
2. 저장 카메라 설정을 현재 활성 렌더링 모델과 대조하고, 여러 거리/방향/높이의 공통 2D–3D 기준점으로 optical 정합/왜곡을 확인해야 한다. 현재 국소 투영은 참고이며 확정 근거로 승격하지 않는다.
3. 공통 기준점과 독립 거리 reference를 정해야 절대 거리 오차를 평가할 수 있다. 객체 root와 부분 cluster centroid의 차이를 센서 오차로 부르면 안 된다.
4. 원거리/가림/다중 객체 겹침에서 NMS가 진짜 보행자를 억제하지 않는지 평가하고, 라벨을 확보해 confidence 비교를 해야 한다. 현재 관측 손실을 숨기는 temporal box 보간은 추가하지 않았다.
5. ego 주행을 켜지 않은 실제 횡단·부재 장면을 따로 기록해야 한다. 없으면 실제 추적/위험/TTC 검증은 미완료다. 장기 reset/누락/처리 지연 시험도 남는다.

재현 예시(컨테이너 내부, 오프라인 분석은 운영과 분리한 domain):

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-calibration-review-install/setup.bash
# 읽기 전용 관측. 매번 새 폴더 사용. 5Hz/최대 60개로 원본 저장 제한.
python3 /workspace/tools/perception/inspect_pedestrian_inputs.py --duration 12 \
  --capture-rate-hz 5 --max-captures 60 --samples \
  --output /workspace/local_data/pedestrian_validation/calibration_review/user_scene_01
# 원본 TF를 buffer 안에서만 사용; ROS로 재생 발행하지 않는다.
ROS_DOMAIN_ID=173 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
python3 /workspace/tools/perception/review_person_calibration.py \
  --capture-dir /workspace/local_data/pedestrian_validation/calibration_review/captured_exact \
  --old-record /workspace/local_data/pedestrian_validation/person_fusion/live_final/events.jsonl \
  --calibration /workspace/local_data/pedestrian_validation/person_fusion/calibration.candidate.json \
  --output /workspace/local_data/pedestrian_validation/calibration_review/user_review_01
```

근거와 산출물은 `local_data/pedestrian_validation/calibration_review/`에 보존했다: `live_baseline`, `captured_scene`, `captured_exact`, `review_final`, `live_nms_validation`, `morai_camera_current.json`, `native_camera_info_evidence.txt`. 원본 바이너리 사본과 분석 패키지는 `/tmp`에만 두었다. 원래 교정 후보는 false 그대로이며 어떤 새 CameraInfo도 발행하지 않았다.

최종 확인: `git diff --check`, 변경 Python 파일 문법 검사 통과. 임시 `person_calibration_validation`, `fusion_calibration_validation` 프로세스는 종료됐으며 기존 주행 노드는 실행 중이다. 이 작업에서는 운영 노드·MORAI를 재시작하지 않았다. 모든 실제 새 진단은 SHADOW_ONLY/actuation_enabled=false였고, 별도 교정값을 생성·발행하거나 보행자/TTC 확정을 활성화하지 않았다.
