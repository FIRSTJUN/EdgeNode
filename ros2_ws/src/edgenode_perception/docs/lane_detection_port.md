# ProgrammingProject 차선 인식 이식 및 K-City 검증

## 범위와 안전 상태

ProgrammingProject의 카메라 차선 처리만 독립 이식했다. EdgeNode의 기존 `perception_node.py`는 SHA256 비교로 변경되지 않았음을 확인했다. 기존 신호등/보행자 모델, LiDAR, Localization/Planning/Control/APF 동작 및 운영 launch는 이번 작업에서 변경하지 않았다. 운영 MORAI/기존 노드를 재시작하지 않았고 주행을 활성화하지 않았다.

모든 출력은 **SHADOW_ONLY**, `actuation_enabled=false`, `road_boundary_verified=false`, `lane_change_allowed=false`다. 카메라 픽셀을 미터·map 도로 경계로 변환하지 않는다. 차선 검출 결과를 실제 조향·가속·제동 또는 APF 도로 polygon으로 연결하지 않았다.

## 재사용 코드와 설정

원본 위치: `/home/han/ProgrammingProject/ros2_ws/src/edgenode_perception`.

- `lane_tracker.py`는 바이트 단위로 동일하게 복사했다. 원본 SHA256 `582cb0d8d9350fbeac6109530a72d5dea664623ccb4d8edd1feb624c4aa8a55e`.
- 원본 `perception_node.py`의 `make_lane_mask` 메서드를 ROS/LiDAR 의존성 없이 별도 모듈로 추출했다. grayscale → CLAHE(clip=2,8×8) → Gaussian blur(3) → 밝기160/Sobel-X40 → closing(3) → ROI 흐름을 보존했다.
- 이름은 Sliding Window지만 현재 원본 구현은 `sliding_windows=9` 횟수 기반 히스토그램 창이 아니라 **분리된 행별 밝은 run을 연결하는 bounded 추적**이다. `sliding_windows`, `sliding_minpix`는 원본 호환 설정이며 실제 run 연결에는 margin55@640px 등이 사용된다. 다항식 피팅·이상치 제거·양측 명암 대비·지지 구간·곡률/폭/시간 prior를 재사용했다.
- 원본의 한쪽 차선 기본 폭280px@640, 관측된 폭의 EMA, 단일 차선 confidence 상한 .55를 보존했다. 이것은 실제 도로 폭이나 카메라 교정값이 아니다.
- 원본 해시/설정/테스트 출처는 `lane_port_source.json`에 기록했다. 원본 프로젝트에는 이번 조사 범위에서 C-Track 실영상/rosbag이 없었다. C-Track 현장 성능 비교 수치를 만들지 않았다.

| 설정 | C-Track 비교 기준 | K-City 임시 후보 |
|---|---:|---:|
| ROI y 범위/높이 | .55–.98 | .43–.72 |
| 480px 높이에서 ROI | 264–470px | 206–345px |
| 요청 관측 y/높이 | .60(288px) | .54(259px) |
| 나머지 원본 mask/fit 값 | 원본 유지 | 동일 |
| 횡방향 마킹 추가 제거 | 없음 | 기본 false |

실제 640×480 영상에서 하단 보닛과 대시보드가 원본 ROI 대부분을 차지하며, 유효 노면 차선은 더 위에 있었다. 임시 K-City 설정은 상단 노면 지지 구간을 추가하고 하단 포함을 줄인다. 보닛을 완전히 분할한 모델이 아니며, 이 설정은 **한 정지 장면에 근거한 후보**다. 카메라 해상도별 비율 ROI와 원본의 폭 방향 스케일을 사용하지만 다양한 해상도/피치/조명에서 승인되지 않았다.

## 실제 K-City 영상 비교

`local_data/pedestrian_validation`의 원본 `camera_*.bin` 압축 영상 138장(고유 SHA256 138개, 저장 디렉터리 3개)을 순서대로 평가했다. 모두 동일한 정지 차량·보행자·직선 도로/측면 사선 마킹이 보이는 시간적으로 상관된 장면이다. 138개의 독립 주행 장면이 아니다. 각 디렉터리 시작에 temporal prior를 초기화했다.

| 출력 통계 | C-Track 설정을 K-City 영상에 적용 | K-City ROI 후보 |
|---|---:|---:|
| 양쪽 경계 PAIR | 0 | 94 |
| 한쪽 경계/추정 중앙 | 131 | 44 |
| LOST | 7 | 0 |
| 좌측 관측 | 124 | 130 |
| 우측 관측 | 7 | 102 |
| heuristic confidence 중앙값 | .10565 | .45929 |
| 추정 중앙−영상 중앙 중앙값 | −.375px | −.721px |
| 처리시간 중앙값(디버그 포함) | 4.13ms | 5.15ms |

**이 수치는 검출 출력 분포이지 정확도·재현율이 아니다.** confidence는 확률이 아니고, 중앙 편차는 카메라 영상 중심과의 픽셀 차이다. 관측 y도 두 설정에서 다르므로 이 표로 실제 중앙 오차 개선을 주장할 수 없다. 실제 차선 정답 라벨, 미터 단위 횡오차, C-Track 실영상 비교, 오검출/미검출 총수는 미검증/null이다. 처리시간은 이 컨테이너·정지 영상의 측정이며 운영 실시간 주기 보장이 아니다.

대표 영상의 K-City PAIR 오버레이에서는 노란 좌측 경계와 흰 우측 경계에 관측 fit이 정합되는 것을 육안 확인했다. 44장의 한쪽 검출 중 예시 `captured_exact/captures/camera_0003.bin`에서는 흰 우측 경계가 보이지만 양측 명암 대비 조건에 의해 탈락했다(`low bilateral contrast`, base≈461px,y≈284px). 이 프레임의 중앙은 기본 폭 추정에 의존하며 약 +37.34px 영상 편차/confidence .273이었다. 정답 중앙 오차라고 부르지 않는다. 단일 경계에서 중앙 추정이 불안정할 수 있음을 보여주는 사례다.

기존 대비·두께·지지 구간 검사로 측면 사선 마킹/밝은 포장 영역의 후보를 거부한다. 전체 138장의 경계 정답을 작성하지 않았으므로 모든 선택 경계의 정확성을 보증하지 않는다. confidence 임계값을 내려 검출 수만 늘리지 않았다.

### 요청 장면별 상태

| 상황 | 실제 장면 평가 | 현재 결과/한계 |
|---|---|---|
| 직선 | 저장된 실제 영상 138장 | 위 통계. 정지 시점·단일 장면 |
| 곡선 | 미확보 | 원본/신규 합성 곡선 테스트만 통과 |
| 교차로 | 미확보 | 진입·분기에서 차선 의미/경계 선택 미검증 |
| 횡단보도 | 미확보 | 실제 차량 진행 차선의 횡단보도 평가 아님 |
| 버스전용차선 | 미확보 | 파란색·규제 의미·주행 허용 식별 미구현 |
| 차선 변경 구간 | 미확보 | 차선 ID·옆 차선 중심·허용 구간 미구현 |
| 한쪽 가림 | 명시적 실제 가림 실험 미확보 | 실제 한쪽 검출 실패와 합성 가림 테스트 존재 |

### 추가 개선과 비활성 기능

- CLAHE/gradient/양측 ridge 대비·곡선 fit·prior를 보존해 조명/질감 영향을 완화했다. 야간/역광/다른 도로 색상 성능은 미검증이다.
- 선택적으로 긴 수평 성분을 morphology/성분 종횡비로 제거하는 `suppress_transverse_marks`를 구현했다. 합성 정지선/횡방향 막대에서는 제거를 확인했다. 실제 138장에서는 켜도 PAIR94/SINGLE44와 confidence 중앙값이 같았다. 실제 횡단보도 이점·곡선 훼손 여부를 입증하지 못해 **기본 false 유지**다. 정지선/횡단보도의 의미를 인식하는 기능은 아니다.
- 화면 크기 변경, 입력 중단, 디코딩 실패·반복/오래된 stamp에는 prior/현재 형상을 지운다. 센서가 신선하지만 차선이 없으면 `LOST`; 센서 미수신/오래됨은 `UNKNOWN`, confidence=0이다. 과거 차선을 정상 관측처럼 유지하지 않는다.
- 버스전용차선/실선·점선/변경 허용은 색상만으로 추정하지 않는다. `bus_lane_status`, `lane_change_permission`은 UNKNOWN이다.

## 실시간 관측

독립 진단 프로세스로 10초 관측했다. 카메라 메시지는 raw=0, valid=0, 관측자=0이었다. 진단 100건 모두 freshness=false였다. 해당 시점 ROS graph에는 `MoraiSimNode`의 `/camera/image/compressed` BEST_EFFORT publisher 1개가 보였다. 새 노드도 BEST_EFFORT sensor QoS를 사용한다. **그래프의 publisher 존재와 실제 스트림 수신은 다르며, 미수신의 정확한 원인은 이번에 확정하지 못했다.** 운영 노드나 시뮬레이터를 재시작하지 않았다.

따라서 저장된 실제 영상에서의 오프라인 작동은 확인했지만 **현재 실시간 스트림 처리·전 장면 주행 검증은 미완료**다. `local_data/lane_validation/live_01/{summary.json,status.jsonl}`에 기록했다.

## 출력 계약과 APF 준비 상태

기존 명명 규칙을 유지한 진단 출력:

- `/perception/lane_error`: Float32, 영상 중앙 대비 정규화 오차[-1,1], +는 영상 우측. 미검출/미수신이면0이며 이 값만으로 정렬됐다고 해석하면 안 된다.
- `/perception/lane_confidence`: Float32, heuristic confidence. 미수신/오류/LOST에서는0.
- `/perception/debug/lane_image/compressed`: 원본 image stamp/frame_id를 보존한 ROI/선택 경계/관측 지지 구간/중앙/신뢰도 오버레이.
- `/perception/lane_detection_mode`: String, PAIR / SINGLE_INFERRED_CENTER / LOST / UNKNOWN.
- `/perception/lane_geometry`: JSON String. `geometry_units=PIXELS`, `image_frame_id`, 좌/우 x(y) 다항식 계수·관측 지지 구간·픽셀 표본, PAIR의 공통 관측 범위 중앙선, 중앙 편차, freshness/raw/valid 카운터를 제공한다.

단일 경계에서는 관측하지 않은 반대 경계를 만들지 않으며, 양측 관측 중앙선도 비운다. 단일 경계의 스칼라 중앙은 기본/최근 픽셀 폭 추정이고 모드에 이를 명시한다. 각 경계에 기록한 confidence는 전체 추정 confidence이며 독립적으로 검증된 경계별 확률이 아니다(`confidence_scope` 참조).

**옆 차선 중심, 지속되는 차선 ID, 실선/점선/버스 규제, 차선 변경 허가, 옆 차선 점유 확인은 미구현이다.** 후보 여러 개를 찾는 것이 옆 차선 분할/식별을 의미하지 않는다. `adjacent_lane_centers=[]`, `adjacent_lane_status=NOT_IMPLEMENTED`, `lane_change_allowed=false`다. 차선 변경→유지→통과→복귀 상태기계도 이번 차선 이식으로 완성되지 않았다.

현재 APF는 이 픽셀 JSON을 구독하지 않는다. 교정/ground plane/TF 검증 뒤에만 미터 좌표의 경계와 식별·규제·점유 정보를 별도 인터페이스로 내보내고, 기존 APF의 footprint/곡률/안전 게이트에 연결해야 한다. 경계 없이 픽셀 fit을 APF road_polygon으로 전달해서는 안 된다.

## 실행과 디버그 확인

컨테이너에서 분리 설치 환경을 적용한다. 운영 install을 덮어쓰지 않았다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-lane-shadow-install/setup.bash
# 기본값: 비활성, 아무 노드도 시작하지 않는다.
ros2 launch edgenode_perception lane_detection_shadow.launch.py
# 독립 진단만 실행. 기존 노드를 재시작하지 않는다.
ros2 launch edgenode_perception lane_detection_shadow.launch.py enabled:=true profile:=kcity
ros2 topic echo /perception/lane_geometry
ros2 topic echo /perception/lane_confidence
```

`profile:=ctrack`는 원본 파라미터 비교용이다. 둘을 동일 출력 토픽으로 동시에 실행하지 않는다. 설정은 시작 때 고정하며 실행 중 변경을 거부한다(활성화 enabled 제외). 현재 EdgeNode 주행 코드에는 lane_error/confidence 구독 연결이 없고, logger가 해당 진단 토픽을 읽는다. 이후 주행 연결은 별도 검증 없이 추가하지 않는다.

기존 노드 출력과도 분리해 짧게 관측하려면:

```bash
python3 /workspace/tools/perception/check_lane_shadow.py --duration 10 \
  --output /workspace/local_data/lane_validation/new-live
```

이 도구의 출력은 `/perception/lane_validation/*`로 remap되며 자동 종료한다. 원본 압축 영상도 5Hz 이하로 저장한다. 저장 디렉터리는 매번 새 경로를 사용한다.

실시간 디버그는 압축 전송을 지원하는 rqt_image_view 또는 RViz Image 표시로 `/perception/debug/lane_image/compressed`를 확인한다. GUI 자체 실행/구독은 이번에 검증하지 않았다. RViz Camera/Path로 픽셀 경계를 map 경계처럼 표시하지 않는다. 바로 확인 가능한 파일:

- `local_data/lane_validation/recorded_compare_01/comparison.png`: 동일 영상의 C-Track/K-City 설정 비교
- `.../kcity_single_example.jpg`: 우측 미검출·추정 중앙 사례
- `.../frames.jsonl`: 영상별 해시·좌우 경계·편차·confidence·원본 경로
- `.../summary.json`: 집계/세 프로파일 파라미터

재현:

```bash
python3 /workspace/tools/perception/evaluate_lane_port.py \
  --images-root /workspace/local_data/pedestrian_validation \
  --output /workspace/local_data/lane_validation/new-comparison
```

## 파일·빌드·회귀

추가 파일:

- `edgenode_perception/lane_tracker.py`: 동일 원본 추적기
- `edgenode_perception/lane_mask_legacy.py`: 원본 mask 메서드
- `edgenode_perception/lane_pipeline.py`: 순수 이미지 pipeline/픽셀 출력 계약
- `edgenode_perception/lane_detection_node.py`: 독립 ROS2 진단/신선도 처리
- `config/lane_detection.{ctrack,kcity}.yaml`
- `launch/lane_detection_shadow.launch.py`
- `test/test_lane_port_legacy.py`, `test/test_lane_detection.py`
- `tools/perception/evaluate_lane_port.py`, `tools/perception/check_lane_shadow.py`
- `docs/lane_port_source.json`, 이 보고서

수정은 Perception `setup.py`의 lane_detection_node console entry 등록뿐이다. 기존 `perception_node.py`를 덮어쓰지 않았다. 원본 LiDAR/DBSCAN과 sklearn 의존성을 가져오지 않았다.

원본 카메라 회귀16개와 추가14개를 포함해 전체 **964 passed, 4 skipped, 511 subtests passed**(15.58초). 기존 Matplotlib Axes3D 경고1건이 있었다. 결과 `local_data/lane_validation/regression.txt`. 원본 테스트 본문을 보존하고 camera-only adapter만 변경했다.

분리 colcon 빌드 edgenode_perception 성공(1 package, .71초), `/tmp/edgenode-lane-shadow-{build,install,log}` 사용. 기존 morai_ros2_msgs/control 의존성은 기존 install에서 사용했다. 기본 비활성 launch 정상 종료, 기존 perception 파일·원본 tracker 해시 일치 확인, py_compile/git diff --check 통과.

## 실제 차선 변경 주행 전 추가 검증

1. 실시간 카메라 수신을 먼저 복구/확인한다. 시뮬레이션 재생 상태·센서 송신 상태·동일 ROS domain/transport를 읽기 전용 점검한다. publisher 존재만으로 정상이라고 보지 않는다.
2. 사용자가 격리된 MORAI 장면 또는 기존 기록에서 곡선·교차로·횡단보도·버스전용·변경 구간·한쪽 가림을 확보한다. 차량은 정지/주행 비활성 상태로 촬영해도 정적 검출 평가가 가능하다. 운영 차량을 자동 주행시켜 자료를 만들지 않는다.
3. 장면/원본 stamp/카메라 설정을 기록하고, 관측된 좌우 경계와 중앙의 **독립 수동 정답**을 붙인다. 픽셀 위치 오차·미검출/오검출을 평가하며 시간적으로 독립된 held-out 장면을 둔다.
4. 카메라 내·외부 파라미터/좌표축/노면 모델을 실제 기준점으로 승인하고 미터 경계 오차를 검증한다. 현재 미보정 CameraInfo를 채워 넣어 승인하지 않는다.
5. 옆 차선 다중 경계 식별·차선 ID·차선 종류/변경 허용·반대 차선 여부·옆 차선 차량/전체 장애물 점유를 구현한다.
6. 차선 변경·유지·보행자 완전 통과·원차선 복귀 상태기계와 swept footprint·조향률·제동·Watchdog/2m 이탈 보호를 격리 MORAI에서 단계별로 검증한다. 기존 Pure Pursuit/PID 및 로컬 패스는 유지한다.
