# 실제 보행자 장면 검증 및 미검증 항목 차단

2026-11-10 KST. **실제 정지 보행자 2명 장면과 원본 영상의 수동 라벨 부분집합을 검증했다. 요청한 정지 1명·횡단 1명·보행자 없음의 세 장면을 모두 확보하지는 못했다.** 검증 근거가 없는 교정·거리·속도·TTC는 차단하며 운영 주행 노드는 변경하지 않았다.

## 1. 검증한 실제 장면

현재 장면의 `/object_status`에는 Man1(ID 3), Man5(ID 2)가 있었고, 정지한 두 보행자의 위치/속도 필드가 유지됐다. 실제 카메라·LiDAR·TF·odometry·path를 읽기 전용 수집했다. 10초 기준 관측은 LiDAR 92건, 영상/CameraInfo 각 300건, odometry 427건이었다. 일부 CLI discovery 목록만 보고 노드가 없다고 판단하지 않았다.

| 요구 장면 | 실제 확보 범위 |
|---|---|
| A: 정지 보행자 1명 | 기존 정지 **2명** 장면으로 부분 평가. 정확히 1명인 새 배치는 미확보 |
| B: 전방 횡단 1명 | 사용자 장면 조작/새 기록이 없어 미검증 |
| C: 보행자 없음 | 사용자 장면 조작/새 기록이 없어 미검증 |

MORAI나 운영 노드를 재시작하거나 actor를 임의 조작하지 않았다. actor 배치용 서비스는 이번 ROS graph에서 확인하지 못했으며 사용자 UI 조작이 필요한 사항을 [장면 준비 안내](morai_scene_operator_steps.md)에 구체화했다. 단순 검출 0박스를 C의 정답으로 취급하지 않는다.

## 2. 카메라 교정과 출처 분리

기존 저장 설정(640×480, fx=fy=320px, cx=320, cy=240, FOV 저장값 90도)을 투영 후보로 유지했다. 기존 33쌍의 원본 시각 TF 기반 시각화는 가까운 사람과 점군의 국소 대응을 보여 준다. 여러 시야·거리에서 공통 2D/3D 기준점으로 검증한 것이 아니므로 calibration.candidate.json의 verified=false를 변경하지 않았다.

새 진단은 아래 두 출처를 명시적으로 분리한다.

- `calibration_sources.camera_info`: 실제 수신 count/frame/stamp/width/height/K/D/R/P. 실제 최신 수신은 width/height/stamp/K/R/P=0, D=[]인 미보정 값이다.
- `calibration_sources.projection_configuration`: 실제로 투영에 사용한 파일 경로, 해상도, intrinsic, distortion, optical 축 변환, 요청 플래그, 파일의 선언 상태, 검증 근거 상태, 사용 목적.

최종 실제 기록에서 CameraInfo 수신 count=333, 숫자값은 0인 반면 투영 파일의 K는 [[320,0,320],[0,320,240],[0,0,1]], 용도는 CANDIDATE_PROJECTION, evidence_status=UNVERIFIED였다. 수신 자체와 유효 교정을 혼동하지 않는다.

MORAI 네이티브 CCamera가 frame_id만 채운 CameraInfo를 전송하는 원인과 공급자 수정 제안은 [별도 미적용 수정안](morai_camera_info_change_proposal.md)에 정리했다. 실제 renderer projection/취득 시각을 채워야 하며, 임의 K를 발행하거나 빈 행렬을 검증 없이 채우는 방식은 적용하지 않았다.

## 3. 보행자 거리 오차

가까운 후보의 최종 실제 거리 중앙값은 **13.43050m**였다. 이는 base_link XY의 추정 cluster 중심 거리다.

MORAI에서 읽은 원문 위치 필드는 확보했다. 예를 들어 ID 3의 position은 (20.919792,1112.959351,-0.678931), ID 2는 (24.946289,1124.555908,-0.686621)이었다. 그러나 message frame은 ObjectInfo이며 위치가 body/mesh root인지 bbox 중심인지, LiDAR 부분 cluster 중심과 같은 기준점인지 독립 확인되지 않았다. 발행 경로도 추가 읽기 조사했지만 이를 공통 기준점으로 확정할 충분한 현장 근거는 얻지 못했다.

따라서 절대 오차와 상대 오차를 **null/UNVERIFIED**로 기록했다. 이전의 native root 대 cluster 중심 거리 차이는 같은 점의 측정 오차가 아니므로 정확도 근거로 사용하지 않았다.

`scene_metrics.range_error()`는 기준 frame=base_link, 단위=m, PLANAR_BASE_LINK_XY 거리, 검증된 공통 점과 출처를 요구한다. 조건이 없으면 오차를 계산하지 않는다. 유효 기준이 제공되면 signed/absolute/relative error를 구하며 기준 거리 0에서는 상대 오차를 null로 둔다. 계산 경로는 합성 회귀에서 검증했지만 이번 실제 거리 정확도 승인은 하지 않았다.

근거 원문은 `local_data/pedestrian_validation/scene_evaluation/reference_observations.unverified.json`에 보존했다.

## 4. 수동 라벨과 검출 성능

기존의 “118개”는 고유 검출 JSON 118개였고 전부 원본 영상이 보존된 것은 아니었다. 그 로그의 박스 개수만으로 precision/recall을 계산하지 않았다.

이번에는 보존된 실제 원본 12장을 **모델 박스 없는 전체/8배 확대 격자 영상으로 시각 검토하여** 사람 박스를 작성했다. 8장은 5장 간격의 표본이고, 4장은 기본 설정에서 누락이 의심된 실패 사례를 의도적으로 포함했다. 두 사람×12장=24개 라벨이다. 라벨 파일에 image SHA256, source stamp, 검토/완전성, 선택 이유를 보존했다. 박스를 모델 예측에서 복사하지 않았다.

단, 이는 assistant가 작성한 탐색용 시각 라벨로 전문가 교차 검수는 없고, 작은 먼 사람과 anti-aliasing 때문에 약 ±2px 불확실성이 있다. 시간적으로 연관된 한 고정 시점이며 실패 선별 편향이 있다. **일반적인 MORAI/운영 성능이나 독립 hold-out benchmark로 해석하면 안 된다.**

평가 IoU≥0.5, 1:1 최대 cardinality 매칭 결과:

| confidence | 추가 NMS IoU | TP | FP | FN | Precision | Recall | F1 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| .25 | 없음 | 24 | 12 | 0 | .667 | 1.000 | .800 |
| .25 | .5 | 24 | 0 | 0 | 1.000 | 1.000 | 1.000 |
| .35 | 없음 | 20 | 1 | 4 | .952 | .833 | .889 |
| .35 | .5 | 20 | 0 | 4 | 1.000 | .833 | .909 |
| .40 | .5 | 14 | 0 | 10 | 1.000 | .583 | .737 |
| .50 | .5 | 5 | 0 | 19 | 1.000 | .208 | .345 |

기본 .35/.5에서 누락 4개는 모두 먼 사람이며 camera_0007/0008/0009/0012에 해당한다. NMS 전의 추가 FP는 중복 박스 사례로 확인했다. FP/FN 인덱스와 frame별 수치는 metrics.json에 있다. 예시 이미지 `example_miss.png`, `example_duplicate.png`도 저장했다.

.25/.5가 이 작은 부분집합에서 좋은 수치를 냈어도 실제 부재/가림/이동 장면을 평가하지 않았으므로 기본 confidence=.35를 바꾸지 않았다. IoU=.3/.5/.7 비교도 수행했지만 이 표본으로 최적 일반 설정을 주장하지 않는다. 라벨·예측 hash가 다른 영상이 섞이거나 label이 없으면 임의 수치를 만들지 않도록 평가 함수를 구성했다. label이 없는 경우 precision/recall/F1은 null이다.

평가 자료:

```text
local_data/pedestrian_validation/scene_evaluation/manual_labels/
  labels.json                  # 12장, 실패 사례 포함
  labels_8_periodic.json        # 첫 8장 라벨 보존
  contact_1.png, contact_2.png, contact_failures.png, full_frames.png
  example_miss.png, example_duplicate.png
.../labeled_subset_metrics/             # 초기 8장 결과, 전체 성능 아님
.../labeled_failure_subset_metrics/     # 최종 12장 결과
```

이 2D 라벨은 카메라의 3D 교정 기준점이나 거리/속도 reference가 아니므로 위험 판정 승인으로 사용하지 않았다.

## 5. 정지·이동 추적

새 게이트를 적용한 별도 실제 진단 12초에서 가까운 후보는 ID 1을 유지했다. map 위치 창 기반 유효 속도 중앙값은 **0.02037m/s**, 최대 **0.07984m/s**였다. 실제 scene의 native 속도는 0이고 위치/영상은 정지 상태였다. 이는 정지 상태에서 보이는 추정 drift 관측이며 **일반 속도 정확도 검증**은 아니다.

이동/횡단의 속도 크기·방향·ID switch, 사람 없는 장면의 오검출/유령 track은 실제 자료가 없어 미검증이다. 기존 합성 추적·누락 유지·track 만료 회귀는 통과했다. 현재 확정 보행자 수가 0인 것은 교정 차단 상태이며 실제 장면에 사람이 없다는 뜻이 아니다.

## 6. TTC와 새로운 검증 근거 게이트

기존 상대 속도·차량 footprint·경로 교차·관측 age 보상 계산을 유지했다. 다음 검증을 독립 항목으로 분리했다.

- calibration: 공통 target 재투영 등의 근거.
- distance: 동일 기준점·base_link planar 거리·m 단위.
- velocity: 검증된 위치/속도 기준 및 시간 기준.
- ttc: 실제 교차/충돌 시간 또는 같은 정의의 TTC reference.

새 `validation_evidence_path`는 기본 빈 값이다. 단순 `calibration_verified=true` 또는 후보 JSON의 verified=true만으로 분류/위험 판정을 통과하지 못한다. 검증 manifest는 현재 calibration 파일 hash, 실제 reference의 frame/단위/점 정의/출처, nonzero sample 수, 기록된 오차와 사용자가 정한 acceptance limit, 해시가 일치하는 측정 artifact를 요구한다. 거리의 공통 점과 속도/TTC의 시간 기준을 별도로 검사한다. acceptance 기준의 실제 값은 임의로 만들지 않았고 제공된 예시는 전부 UNVERIFIED다. 해시는 파일 일치 검사이며 물리적 검증을 대신하지 않는다.

- 교정 근거 없으면 사람 확정을 차단한다.
- 교정/거리/속도 중 하나라도 미검증이면 TTC 계산을 승인하지 않는다.
- 위 세 가지가 검증됐어도 TTC 실제 검증이 없으면 candidate_ttc_s만 분리할 수 있고 ttc_s는 null, risk_evaluation_status=UNKNOWN이다.
- 오래된 artifact·변경된 calibration·잘못된 단위·허용 오차 초과·검증되지 않은 공통 점은 차단한다.

최종 실제 출력 **112건 모두 risk=null, risk_evaluation_status=UNKNOWN, actuation_enabled=false**였다. 차단 사유는 CALIBRATION_UNVERIFIED, DISTANCE_UNVERIFIED, VELOCITY_UNVERIFIED, TTC_UNVERIFIED였다. 실제 TTC 오차는 계산하지 않았다.

ego가 정차한 채 전방 10m 이상에서 보행자가 횡단하면 경로 점유는 있어도 현재 차량 footprint와의 유한 TTC는 없을 수 있다. 계획 속도나 가상의 ego 속도를 실제 측정으로 대신해 숫자를 만들지 않는다.

## 7. 수정 파일·테스트·빌드

추가:

- `edgenode_perception/validation_evidence.py`: 검증 근거/단위/공통 점/시간/파일 hash 게이트.
- `edgenode_perception/scene_metrics.py`: 1:1 detection metrics와 조건부 거리 오차.
- `test/test_validation_evidence.py`, `test/test_scene_metrics.py`.
- `tools/perception/evaluate_pedestrian_scenes.py`: 원본 hash로 묶인 수동 라벨에 대한 재현 가능한 실제 부분집합 평가.
- 이 보고서, 장면 조작 안내, 미적용 MORAI 수정안.

수정:

- `pedestrian_fusion_node.py`: 증거 게이트, 정확도 상태, 실제 CameraInfo와 사용 설정의 출처 분리.
- `config/pedestrian_fusion.yaml`: 비어 있는 validation_evidence_path 기본값.
- `test/test_person_nodes.py`: flags-only 우회 거부, 거리/속도/TTC 미검증 차단 테스트. synthetic fixture는 명시적으로 합성 전용이며 운영 근거가 아니다.
- 기존 보고서의 후속 링크.

검증 결과: **900 passed, 4 skipped, 511 subtests passed**, 14.41초. 기존 Matplotlib Axes3D 경고 1개. 네 ROS 패키지 회귀 및 기존 도구 테스트를 ROS_DOMAIN_ID=173, PYTEST_DISABLE_PLUGIN_AUTOLOAD=1로 실행했다. 기존 launch-testing/pytest hook 문제를 회피한 조건이다.

Perception 분리 colcon build 성공(1 package finished). `/tmp/edgenode-scene-validation-{build,install,log}`를 사용했고 운영 install에 덮어쓰지 않았다. 문법·git diff --check 통과. 기존 Localization/Planning/Control, Pure Pursuit/PID·조향 제한·Watchdog·2m 이탈 제한·신호등 코드를 변경하지 않았다.

## 8. 남은 문제와 다음 단계

1. 사용자가 [A/B/C 조작 안내](morai_scene_operator_steps.md)에 따라 실제 장면과 기준점을 준비해야 한다. UI 위치만으로 공통 점/좌표계가 불명확하면 거리 기준을 승인하지 않는다.
2. [MORAI 네이티브 수정안](morai_camera_info_change_proposal.md)은 별도 개발/공급자 검토용이며 미적용이다. 새 CameraInfo를 만들어 빈 정보를 덮지 않았다.
3. 실제 3D 기준점/거리·이동 속도·TTC 자료와 acceptance 기준이 없으므로 모든 관련 검증 상태를 유지한다. 단일 정지 장면의 2D 부분집합 F1을 이러한 증거로 승격하지 않는다.
4. 실제 이동/부재 라벨과 raw 기록, 원거리/가림/다중 사람 교차를 확대해야 한다. 현재 12장은 작은 실패 분석 자료다.
5. 검증 manifest는 시작할 때 읽는다. 파일/설정을 바꿨다고 실행 중인 기존 노드가 자동 승인되거나 교체되지 않는다. 이번 작업은 별도 임시 SHADOW 노드에서만 확인했고 운영 노드를 재시작하지 않았다.

재현 예(컨테이너 안, 새 output 폴더 사용):

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-scene-validation-install/setup.bash
# 실제 원본/수동 라벨 12장에 대한 오프라인 평가. ROS를 구동하지 않는다.
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
python3 /workspace/tools/perception/evaluate_pedestrian_scenes.py \
  --labels /workspace/local_data/pedestrian_validation/scene_evaluation/manual_labels/labels.json \
  --output /workspace/local_data/pedestrian_validation/scene_evaluation/user_label_review_01
# 사용자 장면 준비 후, 주행 없이 실제 센서 기록
python3 /workspace/tools/perception/inspect_pedestrian_inputs.py --duration 30 \
  --capture-rate-hz 5 --max-captures 150 --samples \
  --output /workspace/local_data/pedestrian_validation/scene_evaluation/user_scene_B_01
```

새 실제 기록은 `scene_evaluation/current_baseline`, `scene_evaluation/live_gated/{events.jsonl,summary.json,analysis.json}`에 보존했다. `reference_observations.unverified.json`과 `validation_evidence.unverified.json`은 승인 근거가 아니다. raw 영상/라벨/예측은 사람이 검토할 수 있게 보존했으며, SHADOW_ONLY·actuation_enabled=false·자동 제어 미연결을 유지했다.
