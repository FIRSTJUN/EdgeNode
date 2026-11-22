# main 기준 주행과 확장 기능 분리

기준: `FIRSTJUN/EdgeNode`의 `origin/main`, `74e3ee9537a3938427cf179daec05e197529705b`.
2026-11-14에 `git fetch origin main`으로 확인했다. 커밋 일시는 2026-11-05 UTC이며 제목은
`refactor: remove lattice and tune K-City curve detection`이다.
[기준 Launch](https://github.com/FIRSTJUN/EdgeNode/blob/74e3ee9537a3938427cf179daec05e197529705b/ros2_ws/src/edgenode_bringup/launch/autonomy.launch.py).

## 1. 작업 전 상태와 보존

작업 브랜치는 `planning`이다. 작업 전부터 Planning·Control·Localization·Launch·설정과
다수의 미추적 인식/회피/시험 파일이 있었다. 기존 변경을 reset, checkout, stash로 덮어쓰지 않았다.

백업: `/tmp/edgenode-before-separation-20261114-221040/`.

- `source-and-config.tar.gz`: 기존 `ros2_ws/src` 전체와 `.gitignore`, `compose.yaml`.
- `working.patch`, `staged.patch`: 작업 전 추적 파일의 binary diff.
- `status.txt`: 작업 전 미추적 파일까지 포함한 상태 목록.

모델·데이터셋·기존 실행 결과 디렉터리는 수정하지 않았다. 이 큰 디렉터리의 실데이터를
위 소스 백업에 모두 복제한 것은 아니다. 커밋·푸시·main 브랜치 변경·운영 프로세스 종료는 하지 않았다.

## 2. 실제 main과 작업 전 planning의 차이

| 구분 | GitHub main | 작업 전 planning |
|---|---|---|
| 기본 Launch | Localization, Planning, Control 세 노드 | 횡단보도, 점유 처리, 안전 감시, APF 및 MORAI 시험까지 결합 |
| Planning | 글로벌/로컬 경로, 속도 추천, 기본 FSM, 제한된 drive 세션 | 신호등·횡단보도, 차로 진단, 회피 선택, 정지, 추월, 복구, 시험 정책 추가 |
| Control | Pure Pursuit, PID, 기존 입력 watchdog, 단일 CtrlCmd 출력 | 시험·경로 선택·조향 진단 등의 기능 추가 |
| Localization | GPS/IMU EKF와 기존 토픽 | 추가 센서·상태·복구 관련 변경 |
| 입력 선택기 | 없음 | 개발용 선택기들이 존재하지만 main과 동일한 기본 동작은 아님 |

작업 시작 시 `git diff origin/main -- ros2_ws/src`의 **추적 파일** 차이는 35개였다.
이는 미추적 개발 파일까지 포함한 개수가 아니다.

## 3. 기본 실행 경로

```bash
ros2 launch edgenode_bringup autonomy.launch.py
```

이 명령은 이름과 실행 파일이 각각 `localization_node`, `planning_node`, `control_node`인
세 노드만 시작한다. Perception, 정지, 회피, 추월, 선택기는 시작하지 않는다.

기존 개발 파일을 덮어쓰는 대신 각 패키지의 `main_baseline/`에 main 구현을 고정했다.
설정은 각 패키지의 `config/main_baseline.yaml`로 복사했으며 내용은 기준 main과 동일하다.
`setup.py`의 기본 실행 파일이 이 기준 구현을 가리킨다.

- Localization: main 구현 그대로. 기존 위치 추정, 프레임, 토픽 유지.
- Planning: main의 경로 생성, 기본 FSM, 속도 추천, 세션 제한 유지. 확장 활성 시에만
  원래 추출 시점·위치·구간·진행량을 `/planning/local_path_context`에 추가 발행한다.
  이 진단은 원래 경로나 속도를 바꾸지 않는다.
- Control: main 구현을 그대로 보관하고 `extension_control_node.py`가 상속한다.
  `extension_input_enabled=false`가 기본이며 이 경우 main의 제어 루프를 그대로 호출한다.
  기본 watchdog, Pure Pursuit, PID, MORAI `/ctrl_cmd` 형식과 발행자는 유지한다.

main 자체의 `enable_drive` 기본값은 **false**이다. 기본 Launch 실행만으로 주행을
자동 허가하거나 기존 최대 속도·60초 세션 설정을 바꾸지 않았다.

기본·통합 Launch는 같은 core 실행 잠금을 사용한다. 기존 이름 또는 `/ctrl_cmd` 등
핵심 출력 발행자가 발견되면 새 core를 시작하지 않는다. 기존 노드는 종료하지 않는다.
이 사전 확인에는 약 1.5초의 그래프 발견 대기 시간이 추가된다.

## 4. 확장 기능의 소유 노드

| 패키지/노드 | 책임과 기존 코드 재사용 |
|---|---|
| Perception `lane_detection_node` | 기존 노드·차선 검출 코드 재사용, 중복 구현 없음 |
| Perception `traffic_light_node` | 기존 신호등 인식 보존. 기존 모델 기반 `traffic_light_detector`도 그대로 존재 |
| Perception `traffic_sign_node` | 보존된 `models/traffic_sign_yolo/weights.pt`를 사용하는 독립 표지판 추론. 속도 숫자는 후보로만 발행 |
| Perception `obstacle_detection_node` | 기존 `lane_occupancy_node:main`의 실행 별칭. 동일 LiDAR 시간 동기화·공간 점유·추적 구현 사용 |
| Perception `object_tracking_node` | 이미 점유 처리에서 계산한 보상 추적 결과를 독립 토픽으로 제공. 두 번째 추적기를 돌리지 않음 |
| Planning `obstacle_stop_node` | `detect_path_obstacles`, `current_planning_alignment`, `FunctionalObstaclePolicy` 재사용. 감속·3m 정지·장애물 제거 후 재출발 |
| Planning `obstacle_avoidance_node` | 기존 MGeo 분석기, `OfflineAvoidanceGenerator`, C2 보간, 전체 윤곽 검사 사용. 왼쪽 후보 생성만 담당 |
| Planning `lane_change_node` | 기존 `MoraiOvertake`의 왼쪽 변경·추월·복귀 상태 머신. 고정 후보에 대한 별도 LiDAR 정지 검사 포함 |
| Planning `driving_selector_node` | 확장 경로와 속도를 한 번 선택. 기본 Planning 출력은 재발행하거나 덮어쓰지 않음 |

`ContinuousReference`는 Perception에서 Planning의 `continuous_reference.py`로 옮겼고,
기존 Perception 모듈은 이를 import한다. 기존 입력 검증·보간·미분 로직을 유지했다.
도구의 전체 차량 윤곽 경계 검사도 Planning에서 공유한다. 패키지 순환 의존성은 추가하지 않았다.

기존 결합형 `planning_node.py`, `control_node.py`, `localization_node.py`, 설정,
`simulation_drive.py`, `morai_obstacle_test.py`, `morai_overtake.py`, APF/회피 생성기,
복구·조향 진단 코드는 보존했다. 기존 결합형 실행 파일은 `legacy_planning_node`,
`legacy_control_node`, `legacy_localization_node`로 등록하고 Launch는
`autonomy_legacy_development.launch.py`에 보존했다. 새 기본/통합 Launch는 이를 사용하지 않는다.
`SimulationDrive`의 세션·ExternalCtrl 시험 정책은 보존된 시험 구현에 남고,
새 정지 노드는 그 하위의 독립 장애물 정지 정책을 직접 재사용한다.

## 5. 실행 명령

빌드와 기존 센서/지도/모델 경로 준비 후 ROS2 환경과 워크스페이스를 source한다.

```bash
cd ros2_ws
colcon build --packages-up-to edgenode_bringup
source install/setup.bash
```

**기본 세 노드만 실행:**

```bash
ros2 launch edgenode_bringup autonomy.launch.py
```

**정지 기능을 연결하는 통합 시험:** 기본 core를 별도로 실행하지 않은 상태에서 아래 하나를 사용한다.
회피·차선 변경은 기본으로 실행하지 않는다. 기존 main처럼 주행 허가는 별도이며 기본 false이다.

```bash
ros2 launch edgenode_bringup autonomy_experimental.launch.py
```

**회피 후보와 비활성 상태 머신까지 관찰:**

```bash
ros2 launch edgenode_bringup autonomy_experimental.launch.py \
  start_avoidance:=true start_lane_change:=true
```

상태 머신과 선택기 연결을 명시적으로 켜려면 여기에 `lane_change_enabled:=true`를 추가한다.
이 옵션이 차로·충돌·관측 범위·복귀 증거를 생성하거나 통과시켜 주지는 않는다.
현재 실측 증거가 없는 상태에서는 실행이 차단된다.

**각 기능을 따로 실행:** 아래 Launch들은 Localization·Planning·Control을 생성하지 않는다.

```bash
ros2 launch edgenode_bringup perception_extensions.launch.py
ros2 launch edgenode_bringup obstacle_stop.launch.py
ros2 launch edgenode_bringup obstacle_avoidance.launch.py
ros2 launch edgenode_bringup lane_change.launch.py
ros2 launch edgenode_bringup driving_selector.launch.py
```

개별 실행 파일도 다음처럼 실행할 수 있다. 차선 설정·모델·지도 인자를 함께 제공하는
위 Launch를 우선 사용하며, 이미 실행된 같은 기능을 중복 실행하지 않는다.

| 노드 | 개별 실행 명령 |
|---|---|
| 차선 | `ros2 run edgenode_perception lane_detection_node` |
| 신호등 | `ros2 run edgenode_perception traffic_light_node` |
| 표지판 | `ros2 run edgenode_perception traffic_sign_node` |
| 장애물 검출 | `ros2 run edgenode_perception obstacle_detection_node --ros-args -r __node:=obstacle_detection_node` |
| 추적 결과 | `ros2 run edgenode_perception object_tracking_node` |
| 장애물 정지 | `ros2 run edgenode_planning obstacle_stop_node` |
| 회피 후보 | `ros2 run edgenode_planning obstacle_avoidance_node --ros-args -p design_file:=<시험모델.json>` |
| 차선 변경 | `ros2 run edgenode_planning lane_change_node` |
| 단일 선택기 | `ros2 run edgenode_planning driving_selector_node` |

수동으로 연결할 때 core는 **한 번만** 다음처럼 시작한다.

```bash
ros2 launch edgenode_bringup autonomy.launch.py extensions_enabled:=true
```

`extensions_enabled`는 시작 시 선택하는 호환 계층 옵션이다. true이면 경로 추출 문맥을
발행하고 Control이 단일 선택 입력을 사용한다. 선택기가 없거나 입력이 만료되면 정지한다.
false인 기본 core에 확장 노드를 실행해도 `/ctrl_cmd`에는 영향을 줄 수 없으며,
정밀 경로 문맥이 없는 정지·회피 결과는 입력 미완료로 처리한다.

이미 통합 시험을 실행했다면 같은 확장 Launch를 다시 실행하지 않는다. 기존 인식 노드가
이미 있다면 통합 시험은 `start_perception:=false`로 실행하고 필요한 기존 출력을 사용한다.
지도는 기존 `/workspace/local_data/kcity_mgeo`, 모델은 기존 `/workspace/models/...` 경로를
기본으로 한다. 인식·회피 단독 Launch의 `map_dir`, `design_file`, `traffic_sign_model`로 해당
확장 입력 경로를 지정할 수 있다. 이 인자는 기본 Planning의 지도 설정을 변경하지 않는다.

**확장 정책을 명시적으로 비활성화하여 기본 경로·속도로 복귀:**

```bash
ros2 param set /driving_selector_node lane_change_enabled false
ros2 param set /driving_selector_node stop_enabled false
```

정지 노드 자체는 `enabled=false`로도 비활성화할 수 있다. 정책이 활성 상태인데 프로세스가
끊기거나 입력이 만료된 경우는 명시적 비활성화와 다르며 정지한다. 기본으로 완전히 돌아가는
다음 실행에서는 옵션 없는 기본 Launch를 사용한다. 운영 중인 노드를 자동으로 재시작하지 않는다.

## 6. 토픽과 메시지 연결

| 발행 → 구독 | 토픽 | 메시지/단위 |
|---|---|---|
| Localization → 기본 Planning/Control 및 확장 | `/localization/odometry` | `nav_msgs/Odometry`, map/base_link |
| 기본 Planning → 기본 Control 및 확장 | `/planning/global_path`, `/planning/local_path` | `nav_msgs/Path`, map XYZ m |
| 기본 Planning → 기본 Control 및 확장 | `/planning/target_speed` | `std_msgs/Float32`, km/h |
| 기본 Planning → 확장, 명시적 활성 시 | `/planning/local_path_context` | `std_msgs/String` JSON, 원래 추출 문맥 |
| LiDAR/TF/odom → 장애물 검출 | 기존 `/lidar/points`, `/tf`, `/tf_static` 등 | 기존 센서 메시지와 QoS 유지 |
| 장애물 검출 → 정지/회피/추월 및 추적 출력 | `/perception/lane_occupancy` | 기존 `String` JSON, 측정 시각·점유·추적 보존 |
| 추적 출력 → 외부 소비자 | `/perception/tracked_objects` | `String` JSON, 원본 추적 ID·시간·불확실성 |
| 표지판 → 외부 소비자 | `/perception/traffic_signs` | `String` JSON, 검출 및 제한 속도 후보 km/h |
| 정지 → 선택기/차선 변경 | `/planning/obstacle_stop_request` | `String` JSON, target_speed_kmh, hard_stop, TTL, 기본 경로 hash |
| 정지 → 차선 변경/진단 | `/planning/obstacle_observation` | `String` JSON, 검출 상태·측정 시각·정합성·거리 |
| 회피 → 차선 변경/진단 | `/planning/avoidance_candidate`, `/planning/avoidance_candidate_path` | `String` JSON / `Path`, 생성만 수행 |
| 기존 검증 출력 또는 증거 제공자 → 차선 변경 | `/planning/avoidance_shadow` 또는 `/planning/lane_change_evidence` | `String` JSON, 기존 필수 증거 검사 |
| 차선 변경 → 선택기/진단 | `/planning/lane_change_proposal`, `/planning/lane_change_state` | `String` JSON / `String` |
| 차선 변경 → 진단 | `/planning/lane_change_candidate_path` | `Path` |
| 선택기 → 활성화된 Control 호환 계층 | `/planning/selected_input` | 단일 `String` JSON, 경로·속도·기본 경로 hash·TTL을 함께 전달 |
| Control → MORAI | `/ctrl_cmd` | 기존 `morai_ros2_msgs/CtrlCmd`, 유일한 차량 명령 출력 |

선택 결과에는 `stamp_s`, `valid_until_s`, `frame_id=map`, `normal_path_hash`, `path_hash`,
`points_xyz`, `target_speed_kmh`, `state`가 있다. 경로 hash는 이 인터페이스에서 XYZ 전체를 사용한다.
기존 알고리즘의 XY 기반 `route_id`와 혼용하지 않는다. 선택 결과는 0.1초 lease이고,
Control은 원래 입력 watchdog도 계속 검사한다. 선택 속도는 main의 목표 속도를 높일 수 없다.

선택기와 Control은 기대한 단일 발행자 이름도 검사한다. 원래 경로가 바뀌어 선택 결과의
hash와 다르거나 두 발행자·잘못된 경로·만료 결과가 들어오면 정지한다.
추월 중에는 고정된 선택 경로를 별도로 장애물 검사한 결과만 사용할 수 있다.
기본 장애물 입력 자체가 불량이면 추월 출력으로 이를 우회하지 않는다.

## 7. 보존한 기능과 검증 한계

- LiDAR 시간 동기화와 정확한 측정 시각 TF/odometry 보간: 기존 점유 처리와 검출 함수 유지.
- 0.5m 정합성, 글로벌 경로의 원래 구간 검사, 반복 경로 문맥 검사 유지.
- 단조 진행량 때문에 로컬 시작점이 차량보다 앞에 잘리는 경우: 기존 글로벌 구간 투영으로 검사.
- 속도 기반 감속과 3m 목표 간격, 전진하는 새 측정이 1초간 무검출일 때 재출발하는 정책 유지.
- MGeo 인접 차선 검색, 왼쪽 후보, C2 연결·곡률·조향 변화·전체 윤곽 검사는 기존 생성기 재사용.
- Pure Pursuit에 대한 회피 경로 전달은 단일 선택 입력으로 처리.
- 기존 추월·원래 차선 복귀 상태 머신과 필수 증거 검사는 유지.

**현재 확인되지 않았거나 제한된 사항:**

1. 실제 MORAI 주행은 이번 작업에서 실행하지 않았다. 3m는 기존 미인증 시험 차량 모델의
   윤곽·점유 기반 목표이며 실제 차량 범퍼 간 3m를 실측 검증한 결과가 아니다.
2. 새 표지판 노드는 기존 모델 자산을 사용하지만 실제 카메라/모델 추론 정확도와 MORAI 연결은
   이번 검증 범위가 아니다. 모델/ultralytics가 없으면 `MODEL_UNAVAILABLE`를 발행한다.
3. 실제 차로 허가·충돌·전체 경로 관측·복귀 연결의 검증 증거를 자동 생성하지 않았다.
   기존 `MoraiOvertake`가 요구하는 8개 조건이 미확인이면 `CHECK_LEFT_LANE`/정지로 남는다.
   기본 실측 입력만으로 완전한 추월 실행이 가능하다고 주장하지 않는다.
4. 회피 후보의 LiDAR 물체 크기는 관측된 범위이며 실제 물체 외형/방향 인증이 아니다.
   도로 경계가 없으면 기존 생성기처럼 경계 상태는 UNKNOWN으로 남는다.
5. 기본 main과 확장 입력은 여러 ROS 토픽으로 전달된다. 원본 경로 hash가 바뀌는 경계에서
   선택 결과가 다음 주기와 맞지 않으면 일시 정지할 수 있다. 이를 실제 주행에서 평가하지 않았다.
6. 기존 APF·안전 진단·복구·조향 시험 기능은 보존된 개발 코드에 남지만 새 기본 실행에 섞지 않았다.
7. 실제 카메라 기반 차선 기하에는 기존 카메라 보정·검증 자료가 필요하다. 노드 생성 성공이
   유효한 차선 기하나 모델 인식 정확도를 검증했다는 뜻은 아니다.

## 8. 변경 파일과 테스트

이번 작업에서 실제 추가·변경한 파일은 같은 디렉터리의 `main_extensions_changed_files.txt`에 기록한다.
작업 전부터 있던 사용자 변경 전체를 이번 변경으로 계산하지 않았다.

컨테이너 `morai-humble-gui`의 `/tmp/edgenode-separation-20261114`에 소스 사본을 만들었다.
운영 소스 경로와 설치 공간을 덮어쓰지 않았다. 테스트 ROS 도메인은 `187`이다.
호스트에는 ROS2가 없고 컨테이너에는 일부 Python 의존성이 없어 pyproj/SciPy/Shapely를
컨테이너 `/tmp`의 임시 Python 경로에만 준비했다. Perception 생성 확인에는 OpenCV도
임시 경로에 준비했다. OS 패키지나 운영 Python 환경을 바꾸지 않았다.

빌드·시험의 최종 결과와 재현 명령은 `main_extensions_validation.txt`에 기록한다.
main에서 가져온 원본 회귀 테스트, 독립 노드의 실제 ROS 메시지 콜백 시험,
기존 장애물·경로 정합성·회피·추월 회귀, Launch 중복 거부 시험을 구분한다.
이 결과는 시뮬레이터에서 주행을 검증한 결과와 다르다.
