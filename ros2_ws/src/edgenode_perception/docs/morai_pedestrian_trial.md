후속 APF 구현과 현재 시각화/선택 동작: [apf_pedestrian_shadow.md](apf_pedestrian_shadow.md). 아래는 APF 확장 전 시험 모드 구현 기록이다.

# MORAI 보행자 시험 모드 구현·검증 보고

## 현재 범위와 제한

기본 비활성화인 별도 launch/config를 추가했다. 기존 Localization/Planning/Control 소스·설정·autonomy launch는 이번 작업에서 변경하지 않았다. 기존 ROS2/MORAI 프로세스를 재시작하거나 주행을 활성화하지 않았다. `/ctrl_cmd`, `/planning/local_path`, `/planning/target_speed`에는 새 노드가 발행하지 않는다.

**현재 구현은 1단계 미승인 후보 시각화와 2단계 격리 정지 명령 수신 시험까지다. 안전한 회피 주행이 완성되거나 승인된 상태가 아니다.** 교정·거리·속도·TTC 기준값과 차선/도로 경계·전체 장애물 점유 검증 자료가 없으므로 3단계는 launch와 노드 양쪽에서 항상 거부한다. 도로 검증을 `true` 파라미터로 우회하는 기능은 제공하지 않는다.

## 알고리즘과 Planning/Control 인터페이스

- 기존 융합 진단의 `pedestrian_risk.motion`, `path_conflict`, `validation`, `calibration_verified`를 읽는다. 미수신·오래된 수신/원본 stamp·좌표계 불일치·비유한 값은 정지 유지한다. UNKNOWN을 CLEAR로 바꾸지 않는다.
- 이동/불확실 보행자의 경로 충돌은 STOP_HOLD이며 좌우 후보도 생성하지 않는다. 관측이 사라지거나 오랜 시간이 지나도 재출발하지 않는다. 횡단 완료/도로 점유를 검증하는 공급자가 없으므로 현재 재출발 로직은 잠겨 있다.
- 좌우 미승인 기하 후보는 기존 `avoidance_candidate`를 재사용한다. 로컬 경로를 0.1m 간격으로 보간하고 `64*u^3*(1-u)^3` 오프셋 ±1.8m를 적용한다. 양 끝 오프셋·1차·2차 미분이 0인 형상으로 원래 경로에 복귀한다. 원래 경로가 불연속이면 이 형상만으로 전체 접선/곡률 연속성이 증명되지는 않는다.
- 기존 wheelbase=2.84m, 최대 휠각=0.610865rad, steering_limit=0.7의 곡률 한계를 적용한다. 경로에서 2m 이상 벗어난 현재 위치는 거부 사유에 기록한다.
- 알려진 추적 위치에는 반길이 2.8m·반폭 1.3m를 감싸는 보수적 원형 footprint와 최소 객체 반경 .35m, 추정 불확실성, 여유 .8m, 표본 여유 .05m로 충돌을 검사한다. 이 검사는 누락 객체·도로 밖 공간의 안전을 증명하지 않는다. 더 큰 장애물 전체 크기나 차선 침범은 검증되지 않았으므로 모든 후보는 `approved=false`이다.
- 도로/차선 경계·전체 장애물 점유·반대 차선 침범 검사 공급자는 아직 없다. 따라서 후보 통과/충돌 여부와 무관하게 도로 미검증 거부가 남는다. 중앙을 막는 보행자는 2m 제한 안에서 우회가 불가능할 수도 있다.
- 현재 목표 속도는 항상 0km/h이다. 검증된 제동 성능이 없으므로 주행 중 감속 프로파일 또는 안전 정지거리를 보증하지 않는다. 실제 차량에 정지 명령을 보내는 구현이 아니다.
- 시험 Path는 기존과 같은 `nav_msgs/Path`이고 속도는 `Float32` km/h이다. **미승인 후보를 Control 입력으로 사용하지 않는다.** 2단계에서는 시험 Control에 목표 속도 0과 빈 Path를 전달해 기존 안전 정지를 실행한다.
- 기존 Control 구현을 수정 없이 별도 인스턴스로 사용한다. 출력은 `/pedestrian_test/ctrl_cmd`이며 MORAI 명령 구독자와 연결되지 않는다. 기존 Pure Pursuit/PID/Watchdog/안전 정지/조향 0.7 설정을 유지한다. 정상 경로 추종·코너 감속은 기존 운영 체계가 계속 담당한다.

## 단계별 실행

컨테이너 안에서 실행한다. 운영 install을 덮어쓰지 않고 분리 빌드했다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-morai-trial-install/setup.bash
# 기본값: 아무 노드도 시작하지 않는다.
ros2 launch edgenode_perception pedestrian_morai_trial.launch.py
# 1단계: 후보와 거부 사유 시각화만 활성화한다.
ros2 launch edgenode_perception pedestrian_morai_trial.launch.py enabled:=true stage:=1
```

RViz에 `/pedestrian_test/candidate_left`, `/pedestrian_test/candidate_right`의 Path를 추가한다. 표시되는 경로는 **사용이 거부된 기하 후보**이며 주행 가능 경로가 아니다. 원본/수신 stamp가 .5초 이상 오래되거나 진단/위치/경로 입력이 없으면 빈 Path로 지운다.

```bash
ros2 topic echo /pedestrian_test/status
ros2 topic pub --once /pedestrian_test/emergency_stop std_msgs/msg/Bool '{data: true}'
```

비상 상태는 래치되며 false로 해제하지 못한다. 현재 모든 시험은 시작부터 정지 유지한다. 이 토픽은 시험 노드만 대상으로 하며 기존 운행 노드의 비상 정지를 대신하지 않는다.

2단계는 ego 정지 상태의 실제 1단계 상태 로그 10개 이상과 검토 기록이 있어야 한다. 검토 JSON은 `schema:1`, `stage:1`, `reviewed:true`, 검토자 `reviewer`, `scope:"ISOLATED_MORAI_STOP_SINK"`, 상대 로그 경로 `log_path`, 로그 SHA256 `sha256`을 요구한다. 각 JSONL 행은 stage=1, actuation_enabled=false, target_speed_kmh=0, state=STOP_HOLD, ego_stopped_valid=true여야 한다. 이는 **정지 명령 수신 시험만** 허용하는 검토이며 교정/회피 승인이 아니다. 현재 확보한 입력 누락 로그로는 이 조건을 충족하지 못한다. 테스트의 synthetic 로그는 실제 검토 근거로 사용하면 안 된다.

```bash
# 실제 정지 로그를 검토한 뒤에만 실행 가능. 현재 승인 기록은 제공하지 않는다.
ros2 launch edgenode_perception pedestrian_morai_trial.launch.py \
  enabled:=true stage:=2 stage_one_record:=/workspace/local_data/REVIEWED-stage-one.json
ros2 topic echo /pedestrian_test/ctrl_cmd
```

2단계에서도 MORAI로의 bridge/remap은 만들지 않았다. 빈 경로/입력 누락에 대한 기존 안전 정지 명령은 accel=0, brake=0.8, front_steer=rear_steer=0이다. 운영 `/ctrl_cmd`에 시험 출력을 재매핑하지 말아야 한다. stage/evidence 런타임 변경도 거부한다. 3단계 입력은 항상 `STAGE_3_BLOCKED`로 실패한다.

실제 센서 입력을 짧게 기록하는 별도 1단계 도구:

```bash
PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:$PYTHONPATH \
python3 /workspace/tools/perception/check_morai_trial.py --duration 10 \
  --output /workspace/local_data/pedestrian_validation/morai_trial/new-stage-one
```

기존 시험 노드와 동시에 실행하지 않는다. 이 도구는 자체 1단계 노드를 만들고 종료하며, 운영 노드를 시작/중지하지 않는다.

## ROS2 토픽과 로그

입력: `/perception/pedestrian_fusion_diagnostics`, `/planning/local_path`, `/localization/odometry`.

출력: `/pedestrian_test/status`, `/pedestrian_test/candidate_left`, `/pedestrian_test/candidate_right`. 2단계에만 `/pedestrian_test/target_speed`, `/pedestrian_test/local_path`와 시험 Control의 `/pedestrian_test/ctrl_cmd`, `/pedestrian_test/control/*` 진단을 추가한다.

상태 JSON은 원본 보행자 위치/속도/ID, 좌우 후보 좌표와 기하/충돌/도로 거부 사유, 목표 속도, 실제 위치, 경로 이탈, 현재 관측의 최소 후보 거리와 검증 여부, `avoidance_available=false`, `avoidance_success=null`을 기록한다. 성공/실패를 실제 회피가 없는데 만들어내지 않는다. 최소 후보 거리는 전체 시험 동안의 실측 최소 여유 거리와 다르다.

## 이번 검증 결과

- 실제 ROS 그래프에는 MORAI 센서·경로·위치 토픽 이름이 있었지만, 새 노드의 5초 관측에서 diagnostic/path/odom 메시지를 하나도 받지 못했다. 발행 빈도·QoS·운영 노드 상태를 추가 조사해야 한다. 원인을 임의로 센서 고장으로 단정하지 않았다.
- `local_data/pedestrian_validation/morai_trial/current_stage_one/status.jsonl` 49개 출력 전부 목표 속도 0, STOP_HOLD, actuation_enabled=false였다. 입력 누락 대응만 확인했다. 이번에 보행자 회피 또는 실측 거리/속도/TTC 정확도를 검증한 것이 아니다.
- 격리 ROS_DOMAIN_ID=174의 합성 통합 테스트에서 기존 Control의 실제 publish 루프가 시험 토픽으로 accel=0, brake=.8, front/rear steer=0을 발행하고 `/ctrl_cmd` 발행자가 없음을 확인했다. 실제 MORAI 전달 시험이 아니다.
- 기본 비활성 launch는 노드를 시작하지 않고 정상 종료했다. 증거 없는 2단계와 모든 3단계 launch는 노드 생성 전에 명확한 사유로 거부됐다.
- 전체 회귀 **913 passed, 4 skipped, 511 subtests passed**(15.25s). 기존 Matplotlib Axes3D 경고 1건이 있었다. 결과는 `local_data/pedestrian_validation/morai_trial/regression.txt`에 저장했다. 분리 colcon 빌드 edgenode_perception 성공(1 package, .70s). 설치 경로 `/tmp/edgenode-morai-trial-install`. 기존 Control과 morai_ros2_msgs는 기존 install의 의존성을 사용했다.

## 추가·수정 파일

추가: `edgenode_perception/morai_trial.py`, `edgenode_perception/morai_trial_node.py`, `config/pedestrian_morai_trial.yaml`, `launch/pedestrian_morai_trial.launch.py`, `test/test_morai_trial.py`, `test/test_morai_trial_ros.py`, `tools/perception/check_morai_trial.py`, 이 문서.

수정: Perception `setup.py`에 실행 파일/launch 설치 등록, `package.xml`에 별도 시험 Control 및 ROS/launch 의존성 추가. 기존 신호등·Localization·Planning·Control 동작 코드는 이번 작업에서 변경하지 않았다.

## 남은 작업

1. 기존 [실제 장면 검증 안내](morai_scene_operator_steps.md)에 따라 ego 정지 상태에서 정지 1명·횡단 1명·보행자 없는 장면을 기록하고 교정/거리/속도/TTC를 실제 기준값으로 승인한다.
2. 차선/도로/반대 차선과 전체 장애물 점유의 좌표계·신선도·coverage를 검증하는 입력과 footprint swept-volume 검사, 경로 접선/곡률 연속성 검증을 구현한다. 로컬 경로 주변을 임의로 주행 가능 영역으로 간주하지 않는다.
3. 제동 능력·지연, 횡단 완료와 재출발 dwell, 측면 최소 거리 및 복귀 완수 기준을 검증한다.
4. 실제 1단계 로그를 검토한 뒤 격리된 정지 명령 수신 시험을 한다. 그 후에도 현재 코드로는 3단계가 열리지 않는다. 독립 MORAI 환경 및 단계별 검증 근거를 확인하는 별도 개발이 필요하다.
