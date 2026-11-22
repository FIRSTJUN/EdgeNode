> 이 방식은 폐기되었습니다. 현재 구조와 명령은 [Planning APF 통합](apf_planning_integration.md)을 사용합니다. 전용 controller/gate의 실제 주행 진입점은 거부됩니다.

# MORAI 전용 저속 APF 주행 시험

2026-11-10. **실행 가능한 별도 ROS2 노드·launch를 구현하고 빌드했다. 실제 센서 환경에서는 비활성 기동·정지 프리뷰·활성화 거부를 검증했다. 차량을 움직이는 시험은 아직 수행하지 않았다.** 현재 승인 조건과 명령 소유권 조건이 충족되지 않았으며 이를 우회하지 않았다.

## 확인한 운영 인터페이스

| 항목 | 실제 인터페이스 |
|---|---|
| MORAI 명령 | `/ctrl_cmd`, `morai_ros2_msgs/msg/CtrlCmd` |
| MORAI 수신자 | `/MoraiSimNode` |
| 차량 상태 | `/ego_vehicle_status`, `morai_ros2_msgs/msg/EgoVehicleStatus`, frame `MoraiInfo` |
| 기존 Control 입력 | `/planning/local_path` (`nav_msgs/msg/Path`), `/planning/target_speed` (`std_msgs/msg/Float32`, km/h) |
| 위치 입력 | `/localization/odometry` (`nav_msgs/msg/Odometry`, map → base_link) |
| 조향·종방향 | 기존 `ControlNode`의 `PurePursuit`, `SteeringDynamics`, `PID` 그대로 |
| 기존 Planning 비활성 | 실제 `/planning_node enable_drive` 조회 결과 `false`. 기존 코드가 이 경우 DISABLED·목표속도 0을 출력함 |
| 경로 생성 | 기존 `generate_curvature_constrained`, 좌/우 `candidates`, 각 `attempts`, `points`, `objective`, `geometry_feasible`, 거부 사유 |

검증 시작 시 `/ctrl_cmd`에 서로 다른 DDS GID를 가진 `control_node` **2개**가 이미 있었다. 최종 확인에서 odometry/local_path/global_path 발행자도 각각 2개였다. 시험 코드는 이를 만들거나 종료하지 않았다.

## 별도 시험 구조

```mermaid
flowchart LR
  S[기존 센서·Localization·Planning] --> A[apf_drive_test: 지도·차선·점유·Frenet 승인]
  A -->|전용 approved_path / target_speed| C[기존 ControlNode 클래스: Pure Pursuit + PID]
  C -->|전용 controller_cmd| G[독립 프로세스 명령 게이트]
  A -->|짧은 유효기간의 승인 decision| G
  S -->|MORAI heartbeat / 위치| G
  G -->|명시적 소유권 인계 후에만| M[/ctrl_cmd → MORAI]
```

- 기존 노드 소스·운영 launch·Localization·Planning·Pure Pursuit·PID를 수정하지 않았다.
- 동일 `ControlNode` 클래스를 `apf_drive_controller`라는 별도 인스턴스로 실행한다. 원래 Control 설정을 읽고 입력/출력 및 디버그 토픽만 `/apf_drive_test/*`로 지정한다.
- 시험용 Control은 `/ctrl_cmd`를 발행하지 않는다. 최종 명령 게이트만 소유권을 획득한 뒤 발행한다.
- 기본 `enabled=false`, `actuation_enabled=false`, `simulator=DISABLED`. 시작 속도는 2km/h, 설정 상한 3km/h다. 실행 옵션만으로 차량이 움직이지 않으며 `/claim_control`과 `/enable` 수동 요청이 추가로 필요하다.
- 모션 게이트가 별도 프로세스여서 APF 계산 지연 중에도 승인/경로/제어 명령 watchdog을 처리한다. APF 평가가 만료되면 정지한다.

## 승인·추종 동작

1. 정지 상태에서 실제 센서·지도·교정·점유 입력을 검토한다. 합성 fixture와 TEMPLATE_UNVERIFIED 파일은 실제 어댑터의 증거로 승인하지 않는다. 지도/교정/점유 입력은 기존 REAL_REVIEWED 계약을 재사용한다.
2. 첫 활성화 전에 해당 세션에서 **실제 정지 보행자의 융합 및 회피·복귀 전 구간 승인**을 확인해야 한다. `preflight_ready=true`가 현재 장면의 성공을 뜻한다. 같은 map/route·provenance의 성공 기록은 메모리에서 최대 60초만 유지한다. `stationary_trial_qualification`에 표시한다.
3. 승인된 정지 보행자가 경로를 막고 있으면 Frenet 좌/우 후보를 평가하고 기존 APF objective로 안전한 후보를 고른다. 기존 생성기의 반발력·비용은 수정하지 않았다. 충분한 수신 글로벌 경로의 30/40/50m 구간만 사용한다.
4. 첫 실제 보행자 사전 검증 후, 현재의 검증된 점유 관측에서 경로가 비어 있으면 저속 NORMAL로 시작할 수도 있다. 단순 빈 tracks 배열만으로 시작 자격을 얻지는 못하며 현재 모든 gate와 차선·충돌·예측 검사를 다시 통과해야 한다.
5. NORMAL에서는 기존 로컬 패스를 사용한다. 새 정지 보행자가 원래 경로를 막으면 완전히 검증된 새 회피·복귀 후보로 전환한다. 후보가 없거나 장애물이 불확실하면 STOP이다.
6. 선택한 궤적·원래 경로/지도 해시·원래 로컬 패스 snapshot을 고정한다. 주행 중 매 프레임 좌우를 다시 선택하지 않는다. 실제 위치에서 시작하는 남은 고정 궤적을 재검증해 전용 Control 입력으로 보낸다.
7. LANE_CHANGE_OUT → ADJACENT_LANE_FOLLOW → LANE_RETURN → NORMAL 순서로 진행한다. 옆 차선의 관측 ID, 차량 외곽의 후방 통과 거리, 복귀 허가·점유를 다시 검사한다. 장애물 트랙 소실이나 반발력 감소를 통과 증거로 쓰지 않는다.
8. 복귀 후에는 현재의 기존 로컬 패스 입력으로 재합류한다. 운영 로컬/글로벌 패스는 덮어쓰거나 재발행하지 않는다.

상태 `DISARMED/PREFLIGHT_READY`는 모션 없는 준비 상태다. 움직임 상태에서 실패하면 `STOP`을 latch하며 `/enable true`나 비상정지 false로 복구되지 않는다. 수동 정지/해제 후 **시험 세션만** 새로 시작해야 한다. 자동 우회 탐색·재시작·복구는 없다.

## 유지한 안전 검사

- 차량 곡률 상한 **0.1604669m⁻¹**, 기존 조향 clamp 0.70, wheelbase 2.84m, 최대 wheel angle 0.610865rad 유지. 실제 Control 명령으로 환산한 곡률도 게이트에서 확인한다.
- 반길이 2.9m·반폭 1.4m, 기존 팽창 장애물 반경·안전거리·footprint 검사 유지.
- 현재 실제 차량 외곽과 전체 촘촘한 후보 경로의 road/occupancy coverage 확인. 옆 차선 유지 부분은 그 차선 corridor 안에 있어야 한다.
- 진입/복귀 각각의 지역별 차선 변경 허가와 목표·원래 차선 ID를 확인한다. 지도 topology만으로 허가하지 않는다.
- 센서/경로 source 및 receive freshness 0.5s, 상호 skew 0.1s, lane confidence·관측 경계·검증된 투영·map-camera 정합을 기존 gate로 검사한다.
- 입력 odom/local/global/lane/fusion/occupancy 발행자는 각각 정확히 하나여야 한다.
- 정지 보행자는 실제 person 융합, 유효 위치, 거리/속도 정확도 검증, STATIONARY 상태가 필요하다. 모든 장애물의 유한하고 검증된 예측 정보가 필요하다.
- 점유 horizon은 실제 저속에서 전체 경로를 통과할 시간 이상이어야 한다. 기존 검사기의 최소 1m/s preview로 저속 시간을 과소평가하지 않도록 추가 검사를 한다. 예: 2km/h로 약 50m를 통과하려면 대략 90초 이상의 예측·커버리지 조건이 요구된다. 불충분하면 승인하지 않는다.
- 기존 곡률 jump 0.04, 조향 변화율 0.3rad/s 기준 유지. 남은 경로 시작점에서 발생하는 단측 차분 오차는 C2 spline 미분으로 계산을 안정화하고 동일 한계로 검사한다. 전체 촘촘한 경로의 진행성·곡률·충돌·coverage를 별도로 검사하므로 coarse evidence 재사용으로 검사를 생략하지 않는다.
- 결정/명령/Control 입력의 watchdog은 0.2s다. 결정에는 원래 입력의 만료 시각을 실어 오래된 판단을 새 stamp로 갱신하지 않는다.
- 브리지 소비자는 `/MoraiSimNode` 하나, 차량 상태 생산자도 MoraiSimNode 하나여야 한다. MORAI mode 명시와 실제 status/위치 정합을 확인한다. namespace와 전용 소스 이름도 잠근다.

이것은 MORAI 시험용 수치 검증이며 실제 차량용 인증이나 연속 swept-volume/동역학 증명을 제공하지 않는다. ROS 이름은 보안 인증이 아니며, 임의 외부 노드의 재명명·동시 발행을 전역적으로 막는 DDS 권한 제어까지 구현한 것은 아니다. 시험 도중 경쟁 발행자가 나타나면 모션을 latch-stop하고 자기 출력 발행자를 철회한다. 다른 발행자까지 임의 종료하거나 그 명령을 덮어쓰지 않는다. 강제 SIGKILL/호스트 장애 시에는 Python watchdog이 실행될 수 없으므로 별도 MORAI/브리지 watchdog 검증이 남아 있다.

## 빌드

아래 명령은 기존 운영 설치를 덮어쓰지 않는 별도 overlay를 만든다. 컨테이너 안에서 실행한다.

```bash
docker exec -it edgenode-autonomous-1 bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
colcon --log-base /workspace/local_data/apf_drive_test/build_logs build \
  --base-paths /workspace/ros2_ws/src/edgenode_perception \
  --packages-select edgenode_perception \
  --build-base /workspace/local_data/apf_drive_test/build \
  --install-base /workspace/local_data/apf_drive_test/install \
  --symlink-install
source /workspace/local_data/apf_drive_test/install/setup.bash
```

빌드는 이미 성공했다. 이후 명령은 이 overlay를 source한 컨테이너 터미널에서 실행한다.

## 비활성 실행과 실제 사전 검사

기본 비활성 실행:

```bash
ros2 launch edgenode_perception apf_drive_test.launch.py
```

실제 데이터 검토만 활성화하되 모션을 허용하지 않는 실행:

```bash
ros2 launch edgenode_perception apf_drive_test.launch.py \
  enabled:=true actuation_enabled:=false \
  map_dir:=/workspace/local_data/kcity_mgeo
```

실제 검토된 파일이 있으면 `evidence_path:=/검토된/지도차선증거.json`, `camera_calibration_path:=/검토된/차선교정.json`을 지정한다. 예제 파일의 false를 일괄 true로 바꾸는 방식은 승인 조건을 충족시키지 않는다.

현재 융합 producer가 없다면 같은 launch의 `start_perception:=true`로 기존 YOLO·융합 구현을 별도 이름으로 실행할 수 있다. `model_path`, `person_calibration_path`, `fusion_validation_evidence_path`를 지정하고, `fusion_topic:=/apf_drive_test/fusion`을 사용해 운영 토픽과 분리한다. `fusion_calibration_verified` 기본은 false다. 이 옵션은 실제 검증이 끝났을 때만 true로 지정하며, 기존 fusion은 파일의 verified·검증 manifest·artifact hash를 추가로 검사한다. 옵션만으로 검증을 대신할 수 없다. OpenCV 차선 producer와 검증된 점유 producer는 별도로 필요하다.

점유 입력 기본 토픽은 `/shadow/lane_maneuver/occupancy`이며 `occupancy_topic`으로 변경 가능하다. 기존 계약대로 REAL_REVIEWED provenance, map_hash, source stamp, verified coverage polygon·prediction horizon·tracks·ground plane 등이 필요하다. 각 track에는 유효 위치·속도·age·uncertainty와 유한한 `uncertainty_growth_mps` 등이 필요하다. 빈 tracks만 발행하거나 존재하지 않는 미래 관측을 안전으로 채우지 않는다. **현재 이 조건을 만족하는 점유 producer가 확보됐다고 보고하지 않았다.**

## 저속 주행 활성화 순서

현재는 제어와 입력 발행자 중복이 있으므로 아래 활성화는 거부된다. 기존 두 제어 발행자와 중복 입력 producer의 기동 원인을 확인하고 **사용자가 명시적으로 운영 인계를 완료**해야 한다. 시험 코드는 기존 노드를 kill/restart하지 않는다. ROS2에는 여기서 사용할 node-kill 표준 명령이 없으므로 존재하지 않는 명령이나 무차별 pkill을 제시하지 않는다. Localization·Planning을 임의 중단하지 말고, 동일한 센서/경로를 하나의 검증된 producer로 정리해야 한다.

인계 확인:

```bash
ros2 topic info /ctrl_cmd --verbose
ros2 topic info /localization/odometry
ros2 topic info /planning/local_path
ros2 topic info /planning/global_path
```

실제 시험 stack이 command 소유권을 얻기 전에는 `/ctrl_cmd` publisher가 **0개**여야 한다. 입력 생산자는 각각 1개, 명령 소비자는 MoraiSimNode만 있어야 한다. 이때 `/ctrl_cmd`를 직접 echo/bag하는 추가 구독도 보수적인 consumer 검사에 걸린다. 시험 명령 관측은 아래 `command_preview`를 사용한다.

실제 데이터 사전 검증 후, **별도 시험 launch만** 종료하고 명시적 MORAI 모드로 시작한다:

```bash
ros2 launch edgenode_perception apf_drive_test.launch.py \
  enabled:=true actuation_enabled:=true simulator:=MORAI_SIMULATION \
  test_speed_kmh:=2.0 \
  map_dir:=/workspace/local_data/kcity_mgeo \
  evidence_path:=/실제로_검토된/지도차선증거.json \
  camera_calibration_path:=/실제로_검토된/차선교정.json
```

실제 파일 경로와 필요한 fusion/occupancy 토픽을 지정해야 한다. 위 placeholder는 실행 가능한 승인 파일이 아니다. launch 인수만으로 주행하지 않는다.

1. 정지 상태에서 `/apf_drive_test/status`의 사전 검증을 확인한다. 첫 주행 전 실제 보행자 회피·복귀 승인 성공이 필수다.
2. 다른 터미널에서 overlay를 source하고 소유권을 수동 획득한다:

```bash
ros2 service call /apf_drive_test/claim_control std_srvs/srv/Trigger '{}'
```

publisher 0 상태가 2초 이상 안정적이어야 하며, MORAI heartbeat·정지 차량·전용 Control이 확인돼야 한다. 성공하면 **브레이크 0.8만 발행하는 OWNED_HOLD** 상태다. 아직 모션하지 않는다.

3. 실제 경로 승인·센서/점유 조건을 모두 통과한 경우에만:

```bash
ros2 service call /apf_drive_test/enable std_srvs/srv/SetBool '{data: true}'
```

성공 응답과 gate의 `actuation_enabled=true`를 확인한다. 불확실하거나 승인 실패면 모션을 허용하지 않는다. 인계 완료 후 승인 실패를 시험할 때는 해당 세션을 수동 활성화하려는 요청이 STOP을 latch하고 실제 단일 게이트가 brake=0.8을 유지한다.

## 비상정지·해제·SHADOW 복귀

즉시 latch 비상정지:

```bash
ros2 topic pub --once /apf_drive_test/emergency_stop std_msgs/msg/Bool '{data: true}'
```

수동 시험 비활성화:

```bash
ros2 service call /apf_drive_test/enable std_srvs/srv/SetBool '{data: false}'
```

둘 다 모션을 정지하고 자동 재개하지 않는다. false emergency 메시지는 latch를 해제하지 않는다. 이후 실제 차량 상태가 정지이고 brake hold가 1초 이상 유지됐을 때:

```bash
ros2 service call /apf_drive_test/release_control std_srvs/srv/Trigger '{}'
```

성공하면 마지막 정지 출력을 보낸 후 시험 `/ctrl_cmd` publisher를 없앤다. 그 뒤 **시험 launch만** Ctrl+C로 종료하고 다음처럼 SHADOW로 다시 실행한다:

```bash
ros2 launch edgenode_perception apf_drive_test.launch.py \
  enabled:=true actuation_enabled:=false \
  map_dir:=/workspace/local_data/kcity_mgeo
```

원래 운영 Control의 재개도 사용자 관리하에 단일 발행자인지 확인한 후 별도로 수행한다. 시험 코드가 이를 자동 재시작하지 않는다. 정상 SIGINT/SIGTERM 종료는 RCL context가 살아 있을 때 정지 출력을 보내고 정리한다.

## 결과 확인

```bash
ros2 topic echo /apf_drive_test/status
ros2 topic echo /apf_drive_test/gate_status
ros2 topic echo /apf_drive_test/command_preview
ros2 topic echo /apf_drive_test/control/steering_diagnostics
```

RViz Fixed Frame은 map. 원본 `/planning/local_path`, `/apf_drive_test/candidate_left`, `candidate_right`, `selected_preview`, `approved_path`를 Path display에 추가한다. `selected_preview`는 정지 상태의 후보이며, `approved_path`는 모션 승인 시에만 채워진 Control 입력이다. `record_dir`는 기존 디렉터리를 덮어쓰지 않는 새 경로를 지정한다.

차량의 실제 이동은 `/ego_vehicle_status`와 `/localization/odometry`에서 확인한다. steering diagnostics·preview만으로 실제 주행 성공을 판정하지 않는다.

## 검증 결과와 수정 파일

- 별도 overlay 빌드 성공. 기존 Control까지 포함해 **240개 테스트와 45개 하위 검사 통과**(6.79초). 신규 정책·게이트 검사와 기존 APF/차선/융합/Control 회귀 검사를 포함한다.
- 합성 직선 정지 보행자: 기존 Frenet/APF 후보 승인, 고정 경로 추종 단계·옆 차선 ID·후방 완전 통과·복귀·NORMAL, 기존 Pure Pursuit/PID 계산을 테스트했다. 합성은 ROS2 실제 모션 입력으로 발행하지 않았다.
- 신규 게이트는 실제 제어 토픽 대신 메모리 sink와 별도 DDS domain 173에서 시험했다. stale 결정·잘못된 조향·비상정지·경쟁 명령원에서 STOP, STOP 뒤 복구 금지를 확인했다.
- 실제 K-City 비활성 launch에서 세 노드 기동·정상 종료, claim/enable 거부, 정지 프리뷰, 기존 두 `/ctrl_cmd` DDS GID 불변을 확인했다.
- 실제 기존 명령은 accel=0, brake=0.65였다. 새 게이트는 소유권을 얻지 않았으므로 **우리 게이트의 brake=0.8이 MORAI로 전달됐다는 end-to-end 검증은 아직 하지 않았다.** 이를 기존 정지 명령 관측과 혼동하지 않는다.
- 실제 주행은 교정·융합·차선·지도 증거·점유 입력 누락/불확실 및 중복 발행자 때문에 차단됐다. 안전 조건을 true로 만들거나 한계를 낮추지 않았다.

추가:

- `edgenode_perception/apf_drive_policy.py`
- `edgenode_perception/apf_drive_test_node.py`
- `edgenode_perception/apf_drive_gate.py`
- `edgenode_perception/apf_drive_command_gate_node.py`
- `edgenode_perception/apf_drive_runtime.py`
- `launch/apf_drive_test.launch.py`
- `test/test_apf_drive_policy.py`, `test/test_apf_drive_command_gate.py`
- `tools/perception/check_apf_drive_test.py`
- 이 문서.

수정: `setup.py`(실행 엔트리), `package.xml`(std_srvs/MORAI 메시지/PyYAML 의존성). 기존 운영 소스·설정 168개 보호 파일은 해시가 동일하다. 테스트·빌드·실시간 결과는 `local_data/apf_drive_test/`에 보존한다. `tests.xml`, `protected_check.json`, `live_release_check/summary.json`과 launch.log를 확인한다.
