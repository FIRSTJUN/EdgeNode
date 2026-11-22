최신 LiDAR TF 처리 보완·실센서 검증은 [pedestrian_lidar_tf_validation.md](pedestrian_lidar_tf_validation.md)를 참조한다. 아래 내용은 이전 시점의 조사 기록이다.

# 보행자 보호 기능: 오프라인 구현 및 검증 보고

후속 실환경 조사: [pedestrian_live_validation.md](pedestrian_live_validation.md). 최신 진단 schema는 2이며 초기 검증 기록과 구분한다.

작성일: 2026-11-09. 현재 상태는 **실험용 shadow 구현**이다. 감지·위험 판단·감속 권고를 운영 제어에 적용하지 않았다. 회피 후보는 오프라인 함수로만 제공한다. 실제 차량 안전성을 입증한 결과가 아니다.

## 1. 기존 구조와 재사용 범위

- Perception: `edgenode_perception/perception_node.py`는 CompressedImage 디코딩만 수행했다. `traffic_light_node.py`, `crosswalk_detector.py`는 별도 인식 노드이다. 재사용할 보행자·LiDAR 클러스터·장애물 회피 구현은 발견하지 못했다.
- Planning: `edgenode_planning/planning_node.py`, `local_path_planner.py`, `speed_planner.py`, `corner_speed_planner.py`, `planning_fsm.py`. 기존 FSM 호출은 `obstacle_avoid_requested=False`이다.
- Control: `edgenode_control/control_node.py`, `pure_pursuit.py`, `steering_command.py`, `steering_dynamics.py`, `path_feasibility.py`. 기존 Pure Pursuit·PID·Watchdog·SAFETY_STOP과 경로 이탈 제한을 변경하지 않았다.
- 기존 `/localization/odometry`, `/planning/local_path`, `/planning/target_speed` 인터페이스를 입력으로 재사용한다. 실제 Planning·Control 코드를 수정하지 않았다. 회피 검사의 조향 곡률 한계는 기존 차량 모델과 동일한 `tan(0.7 * 0.610865) / 2.84`를 사용한다. 이는 설정 모델이며 실측 회전반경 검증을 대체하지 않는다.
- 기존 작업 트리에 다수 변경 파일이 존재했다. 그 변경을 되돌리지 않았다. 이번 패키지 메타데이터 수정은 의존성·entry point 추가에 한정했다.

## 2. 실제 센서 조사 결과와 한계

실행 중 `edgenode-autonomous-1`, `morai-humble-gui` 컨테이너를 확인했다. 운영 노드/MORAI를 재시작하거나 주행을 활성화하지 않았다.

| 토픽 | graph에서 확인한 타입 | 추가 확인 |
|---|---|---|
| `/lidar/points` | `sensor_msgs/msg/PointCloud2` | 한 번 수신한 header.frame_id는 `/map` |
| `/camera/image/compressed` | `sensor_msgs/msg/CompressedImage` | 이미지 원문·stamp 동기 확인 미완료 |
| `/camera/image/compressed/info` | `sensor_msgs/msg/CameraInfo` | 내참수 실수신 검증 미완료 |
| `/object_status` | `morai_ros2_msgs/msg/ObjectStatusList` | 보행자 정답 정보의 진단용 인터페이스 존재 |
| `/localization/odometry` | `nav_msgs/msg/Odometry` | 소스 기본 frame=`map`, child=`base_link` |
| `/planning/local_path` | `nav_msgs/msg/Path` | 소스상 global path와 같은 좌표계, 차량 중심 좌표가 아님 |

후속 8초 동시 구독 조사에서 위 6개 입력 모두 수신하지 못했다. graph 존재와 실제 데이터 갱신은 다르다. LiDAR x/y/z 필드·단위·시각·장착 위치, 카메라 내외참수, 이미지 해상도, 메시지 주기, TF, 실시간 ego/path 일치 여부는 아직 검증되지 않았다. `/map` 헤더만 보고 점군을 map 또는 차량 좌표라고 가정하지 않는다. 신규 노드는 검증한 `base_link` 점군만 받으며 기본 설정에서는 입력을 거부한다. 실제 LiDAR가 다른 좌표라면 stamp에 맞는 검증된 변환을 수행하는 별도 입력 어댑터가 먼저 필요하다. 단순 frame_id 변경은 금지한다.

MORAI 메시지 정의에는 `ObjectStatusList.pedestrian_list`, `num_of_pedestrian`, 객체 position/velocity/size/heading/unique_id가 있다. 데이터의 단위·원점·좌표계는 실수신 비교로 검증해야 한다. 정답 정보는 인식 성능 평가용이며 신규 판단 노드의 입력에 사용하지 않았다.

`tools/perception/inspect_pedestrian_inputs.py`는 8초 읽기 전용 구독으로 header·PointCloud 필드·카메라 메타데이터·ego/path 샘플·보행자 수를 JSON 출력한다. 운전 명령 publisher가 없다.

## 3. 감지·융합·추적

`pedestrian_logic.py`는 검증된 차량 좌표 점군에서 유한점·45m ROI를 선택하고 차량 자체 상자와 설정된 높이 이하 지면을 제거한다. 0.6m voxel의 26-neighbor 연결 성분에서 최소 4점 클러스터의 중심·크기·반경을 계산한다. DBSCAN과 동일한 알고리즘은 아니다. 경사 지면·가림·복수 객체 분리·원거리 희박 점군은 검증하지 않았다. 120,000점 초과는 조용히 일부만 사용하지 않고 입력 오류로 처리한다.

카메라는 CompressedImage를 디코딩한다. 사용자가 검증한 로컬 YOLO 가중치 경로를 주었을 때만 COCO person class=0 검출을 연결한다. 모델 자동 다운로드는 없다. 기본 모델은 비활성이다. 다른 클래스 체계의 모델은 사용할 수 없다. Ultralytics는 선택적 외부 의존성으로 별도 설치·모델 성능 평가가 필요하다.

보행자 확정에는 `calibration_verified=true`, 검증된 base→camera optical 4×4 행렬, 3×3 내참수, 정상 모델 결과, 0.1초 이내 센서 stamp 차이, 양의 depth, 투영 중심과 검출 상자의 1:1 대응을 모두 요구한다. 중복 대응·불일치·미검증 상태는 불확실 장애물로 유지한다. 이 플래그는 교정 절차의 증거를 대신하지 않는다. 중심점 투영은 프로토타입으로, 왜곡·검출 상자 깊이·가림·높이별 overlap에 대한 실험이 추가로 필요하다.

동기화한 odometry의 yaw로 클러스터를 map 좌표로 변환하고 map에서 최근접 예측 위치 기반 ID를 연결한다. 위치 차분으로 속도를 추정하므로 ego 움직임을 정지 물체 속도로 오인하는 문제를 줄인다. 비현실적 속도·신규 track은 불확실성을 크게 유지한다. 다중 객체 교차 ID·공분산 기반 추적·충분한 ego 보간은 아직 구현하지 않았다. 누락 track은 최대 2초 유지한다. 재시각화가 필요하면 노드를 수동으로 다시 시작해 추적 상태를 초기화한다. 운영 노드 자동 재시작은 수행하지 않는다.

## 4. 충돌 판단

차량 현재 로컬 경로의 모든 선분에 객체를 투영해 거리와 경로 진행거리를 구한다. 차량 폭 1.9m, 객체 반경, 안전 여유 0.8m, 위치 불확실성, 미관측 시간, 갑작스러운 방향 변경에 대한 증가 여유를 합친 충돌 통로를 사용한다. 0.2초 간격으로 6초 동안 객체 위치를 예측하고 차량 도착 시간과 겹치는지 검사한다. 도로 옆 충분히 떨어진 객체는 제외하며, 보행자로 확정하지 못한 LiDAR 장애물에도 동일한 보수적 판단을 적용한다.

TTC는 경로상 거리/차속과 예측 도착 시간에 기반한 근사치이며, 충돌이 물리적으로 확정된 시각이 아니다. 제한된 예측 시간, 경로 끝, 장애물 가림, 급격한 ego 회전·분기 경로의 투영 모호성에 대한 추가 검증이 필요하다.

## 5. 감속·정지

shadow 권고는 Planning 속도와 장애물 속도 상한의 최솟값이다. SI 계산 후 진단의 결합 목표 속도는 km/h로 출력한다. 제동거리 모델은 `v*latency + v²/(2*a)`이며 지연 기본값은 0.5초다. `a`는 실제 조건에서 검증한 보수적인 감속 능력이 필요하다. 기본 `braking_decel_mps2=0`은 미검증을 의미하며 정지 유지를 출력한다. 테스트의 2m/s²는 합성 테스트 값일 뿐 실측값이 아니다.

정지 필요·센서 중단·무효 경로 시 정지 latch를 설정한다. 유지 track과 위험이 사라지고 모든 필수 입력이 신선한 상태가 2초 연속 확인돼야 해제한다. 시작 상태도 정지 유지다. source stamp와 monotonic 수신 시각을 함께 확인한다. header가 없는 target_speed는 수신 시각만 확인할 수 있다. 카메라 미검출(정상 이미지의 빈 검출)과 카메라 디코딩 실패/입력 중단은 별도로 진단한다.

**권고를 실제 Planning 속도로 적용하는 구독부는 추가하지 않았다.** 따라서 현 상태에서는 신규 기능이 실제 차량을 감속·정지시키지 않는다. 기존 Control PID 제동의 실측 반응, 통신 지연, 급정지 시 기존 speed slew 제한의 처리, 모든 안전 우선순위 검증 후에만 별도 통합할 수 있다. 모델 추론·점군 처리는 현재 callback 내 동기 실행이므로 처리 지연·추론 정지에 대한 독립 heartbeat/worker 격리도 운영 전 필수 과제다.

## 6. 제한적 회피 후보

오프라인 `avoidance_candidate()`는 기준 경로 법선 방향으로 `64*u³*(1-u)³` 오프셋 bump를 적용한다. 양끝 오프셋·1차·2차 미분이 0인 연속 함수로 기준 경로에 복귀한다. 실제 이산 경로의 접선·곡률 연속성은 샘플링과 기준 경로 품질에 좌우된다. global path는 수정하지 않는다.

설정 조향 한계를 넘는 곡률·경로 충돌·불확실/이동 객체·주행 영역 미검증을 거부한다. 도로/차선 경계를 추정해서 허용하지 않는다. `corridor_check`에 반대 차선·도로 밖·차량 swept footprint의 검증 근거가 없으면 항상 `DRIVABLE_CORRIDOR_UNVERIFIED`로 거부한다. 현재 MGeo에서 검증된 주행 polygon을 추출하는 구현은 없다. 후보 충돌 검사는 경로 선분 중심과 여유 반경에 대한 기초 검사이며 실제 회전 footprint 검증을 대체하지 않는다. 2m 이내 오프셋 제한 또한 기존 경로 이탈 guard를 대체하지 않는다.

ROS 노드는 이 후보 함수를 실행하거나 후보 경로를 발행하지 않는다. 움직이는 보행자 자동 측면 회피와 자동 복귀 조향은 비활성이다. 회피 불가 시 shadow 정지 판단을 유지하며 실제 제어는 기존 시스템만 수행한다.

## 7. 수정·추가 파일과 토픽

- 수정: `edgenode_perception/setup.py`(entry point), `package.xml`(nav_msgs, sensor_msgs_py).
- 추가: `edgenode_perception/pedestrian_logic.py`, `pedestrian_node.py`, `config/pedestrian.yaml`, `test/test_pedestrian_logic.py`, `test/test_pedestrian_node.py`, 이 문서, `tools/perception/inspect_pedestrian_inputs.py`.
- 신규 토픽: `/perception/pedestrian_diagnostics` (`std_msgs/msg/String`, JSON schema=2). 기존 `/perception/...` 명명 방식을 따른다. 노드를 수동 실행한 때만 발행한다.

주요 필드: `pedestrian_count`, `tracks[].distance_m`, `relative_xy_m`(차량 x 전방/y 좌측), `map_velocity_mps`, `age_s`, `uncertainty_m`, `risk`, `hazards[].ttc_s`, `speed_cap_mps`, `combined_target_kmh`, `vehicle_stopped`, `stop_hold`, `stopping_distance_m`, `can_stop`, `avoidance_generated`, `avoidance_reason`, `freshness`(각 입력 source/receive age와 fresh), `perception_error`, `camera_error`, `mode=SHADOW_ONLY`, `actuation_enabled=false`. 미검출은 빈 tracks이며 센서 이상은 freshness/error로 따로 표시한다. 유지 track에는 마지막 관측 이후 age가 포함된다.

## 8. 테스트·빌드

요구한 10가지 시나리오를 오프라인 테스트에 포함했다: 도로 옆 정지, 횡단, 앞에서 정지, 경로 이탈 후 clear dwell, 순간 누락, 카메라/LiDAR 불일치, 입력 중단, 공간 부족, 조향 한계 초과, 기준 경로 복귀. 추가로 미검증 제동·미검증 주행영역·동적 객체 회피 거부·비정상 stamp·비유한 점·point budget·실제 Humble PointCloud2 읽기·yaw 좌표 변환·source stale을 확인한다.

신규 테스트 23개 통과. 전체 결과와 빌드 결과는 아래 최종 검증 기록을 참조한다. 기본 pytest 실행은 설치된 launch_testing 플러그인과 pytest hook 불일치로 실패했으므로 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`로 실행했다. ROS transport 검증은 별도 `ROS_DOMAIN_ID=173`에서 수행했다. 기존 Matplotlib Axes3D 경고는 남아 있다. 실제 MORAI 보행자 시나리오나 실측 제동 시험은 수행하지 않았다.

## 9. MORAI에서 향후 진단하는 방법

운영 적용 절차가 아닌 **정차 상태의 관측 준비 절차**다. 운영 bringup에는 새 노드가 없다. 실행 전 점군 실제 좌표를 실측하고 검증된 base_link 변환·카메라 내외참수·stamp·검출 모델·제동 시험 자료를 확보한다. 근거가 없으면 YAML 기본값을 유지한다. `/object_status`는 인식 결과와 별도로 비교 기록하며 판단 정답으로 공급하지 않는다.

운영 install 디렉터리에 덮어쓰지 않은 이번 빌드 산출물은 컨테이너 `/tmp/edgenode-pedestrian-install`이다. 검토 후 사용자가 수동으로 진단하려면 기존 Humble/워크스페이스 환경에 이 overlay를 source하고 다음 명령을 사용할 수 있다. 기본 설정의 거부/정지 유지 출력은 정상이다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-pedestrian-install/setup.bash
# 오프라인/합성 ROS 입력은 운영과 분리한 domain에서만 발행한다.
ROS_DOMAIN_ID=173 ros2 run edgenode_perception pedestrian_shadow_node --ros-args \
  --params-file /workspace/ros2_ws/src/edgenode_perception/config/pedestrian.yaml
```

실제 MORAI 토픽 관측은 해당 환경의 ROS_DOMAIN_ID에서 별도 검토 후 진단 노드만 실행한다. 합성 센서 publisher를 운영 도메인에 연결하면 안 된다. 진단 노드는 `/ctrl_cmd`, `/planning/target_speed`, `/planning/local_path`를 발행하지 않는다. 센서 토픽 명칭과 clock 설정은 실제 환경과 일치해야 한다. 운영 주행 시험·노드 재시작은 이번 작업에서 수행하지 않았다.

## 10. 비활성 및 미검증 항목

운영 인식·충돌 판단·감속 적용, 자동 회피 조향, 동적 보행자 측면 회피는 모두 비활성이다. LiDAR frame 검증, ground 모델 검증, 카메라 모델과 교정, 실제 동기화, 이동 객체 추적 성능, 드라이버/추론 처리 지연, 제동 능력, swept footprint/차선 polygon, 후보 곡률 연속성과 실제 차량 반응이 미검증이다. 기본값을 바꾸는 것만으로 안전성이 검증되는 것은 아니다.

기존 steering limit=0.7, Pure Pursuit·PID, 코너 감속, 2m 경로 이탈 안전 제한, Watchdog·SAFETY_STOP, 신호등 제어 비활성 설정은 이번 작업에서 변경하지 않았다.

## 최종 검증 기록

- 새 보행자 알고리즘/ROS 어댑터 테스트: **23 passed**.
- Perception·Planning·Control·Localization 전체 회귀: **813 passed, 4 skipped, 511 subtests passed**, 14.11초. 기존 Matplotlib Axes3D 경고 1개.
- 분리 ROS 도메인: `ROS_DOMAIN_ID=173`. `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`과 네 패키지 source 경로를 PYTHONPATH에 지정했다. 설치된 launch-testing 플러그인 자체의 실행은 이 결과에 포함되지 않는다.
- `colcon --log-base /tmp/edgenode-pedestrian-log build --packages-select edgenode_perception --build-base /tmp/edgenode-pedestrian-build --install-base /tmp/edgenode-pedestrian-install`: **1 package finished**, 성공.
- `git diff --check`: 통과.
- 실제 Humble synthetic PointCloud2 시험에서 발견한 structured ndarray 변환 오류를 수정한 후 위 전체 테스트를 재실행했다.
- 실제 MORAI 횡단·실제 제동·운영 속도 결합·회피 조향 검증은 수행하지 않았다.
