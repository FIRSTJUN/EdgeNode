# 기존 Planning → Control 체인의 APF 통합

2026-11-10. **코드 통합과 별도 overlay 빌드, 합성 시나리오 및 실제 K-City SHADOW 입출력 검증을 수행했다. 운영 노드를 교체·재시작하지 않았고 실제 주행은 적용하지 않았다.** 이전 전용 APF controller/gate 주행 방식은 폐기했다.

## 최종 구조

```mermaid
flowchart LR
  R[기존 Planning의 원래 로컬·글로벌 경로] --> P[APF 후보 제공자: 기존 Frenet·안전 검사]
  S[실제 YOLO·LiDAR·OpenCV·지도·점유] --> P
  P -->|검증된 후보 + 입력 만료·경로 hash| A[기존 Planning의 최종 경로 선택기]
  R --> A
  A -->|/planning/local_path + /planning/target_speed| C[기존 control_node 하나: Pure Pursuit·PID]
  C -->|/ctrl_cmd| M[MORAI]
```

- 제어 경로는 기존 `control_node` 하나다. APF는 CtrlCmd를 만들거나 발행하지 않는다.
- 통합 launch는 **Planning과 APF provider만** 생성한다. Control·Localization을 생성하거나 종료하지 않는다.
- 장애물이 생겨도 노드를 종료·교체하거나 제어권을 넘기지 않는다. Planning이 보내는 경로만 바뀐다.
- 원래 글로벌 경로와 로컬 경로 생성 알고리즘을 유지한다. APF 모드에서는 원래 로컬 패스를 `/planning/reference_local_path`로 별도 발행·보존하고, 기존 `/planning/local_path`에는 최종 경로만 한 번 발행한다.
- 정상 경로는 인식된 원본 snapshot의 XYZ를 그대로 사용한다. 회피 동안 원래 경로/map hash 및 최초 로컬 경로 snapshot은 고정된다. 복귀 후 현재의 원래 로컬 패스 추종으로 돌아간다.
- 기존 Control의 입력 토픽·메시지·Pure Pursuit·PID·조향 제한은 바꾸지 않았다.

## 역할과 안전 계약

`PlanningManeuverPolicy`는 기존 APF/Frenet 생성기와 `DrivePolicy`의 수학·안전 검사 함수를 재사용한다. 이 helper 이름의 Drive는 별도 Control을 뜻하지 않는다. 새 제공자는 경로 제안만 발행한다.

- `NORMAL`: 검증된 원래 로컬 패스. 장애물이 없더라도 센서/교정/지도/차선/점유가 불확실하면 진행하지 않는다.
- `AVOIDANCE_CHECK`: 좌우 후보 평가. 최종 경로는 빈 경로, 목표속도 0이다. 이 평가 대기는 terminal STOP과 구분된다. 0.5초 이상 결론이 없으면 STOP이다.
- `LANE_CHANGE_OUT`: 전체 회피·유지·복귀 구간이 검증된 고정 궤적 진입.
- `ADJACENT_LANE_FOLLOW`: 목표 차선 ID와 corridor를 확인하며 옆 차선 유지.
- `LANE_RETURN`: 차량 후미 완전 통과, 보존한 장애물 트랙, 복귀 허가·점유를 다시 확인한 후 복귀.
- `NORMAL`: 원래 차선과 원래 로컬 패스에 재합류.
- `STOP`: 실패·불확실성·만료를 latch. 정상 경로로 fallback하여 장애물을 향해 계속 주행하지 않는다.

시작 전 아직 입력이 도착하지 않은 동안에는 `WAITING_INPUT`으로 0속도를 유지한다. 수동 drive 요청 이후에는 누락/불확실 입력을 STOP으로 latch한다. STOP 이후 enable_drive를 껐다 켜도 해제되지 않는다. 새 시험/운영 세션은 정지 상태에서 사용자 관리하에 준비해야 한다. 자동 재시작·우회 검색·복구는 없다. APF 통합 모드에서는 기존 자동 progress/route recovery 호출도 하지 않는다.

### 검증과 선택의 분리

제공자는 기존 검증 로직으로 실제 좌표계·최신성·교정·지도/차선 일치·차선 변경 허가·점유·차량 외곽·곡률·복귀를 확인한다. 현재 코드가 이러한 조건을 새로 true로 조작하는 경로는 없다. 초기 정보가 불충분하면 모든 제안 검증 flag는 false다.

Planning은 std_msgs/String JSON 한 메시지에 묶인 제안에 대해 다음을 다시 확인한다:

- 단일 지정 provider, 단일 원래 경로/위치/최종 경로·속도 producer.
- Planning epoch, provider session, 원래 글로벌 경로 hash, 실제 발행한 원래 로컬 snapshot의 hash와 stamp.
- source/receive 만료, 실제 입력의 만료 시각. 제안 source/receive lease 0.2초, 입력은 기존 0.5초 기준이다.
- 선택 경로 hash, 현재 차량 위치·방향에서의 시작, 독립 곡률·접선·조향 변화율 검사.
- 최대 곡률 **0.1604669m⁻¹**, 기존 jump 0.04 및 조향 변화율 0.3rad/s 유지. source 표본과 촘촘한 spline 표본을 함께 검사한다.
- 원래 경로를 쓰는 NORMAL은 후보 좌표를 대신 믿지 않고 실제 기억한 원래 XYZ snapshot을 사용한다.
- 실제 적용 시 `/ctrl_cmd` 발행자는 `/control_node` 하나여야 한다. MORAI status/위치와 소비자도 확인한다.

고비용 센서·polygon·동적 점유 검증은 지정된 provider가 담당하며 Planning은 위 계약을 검증한다. 서로 다른 APF 알고리즘을 복제하지 않았다. NORMAL의 차선 변경/복귀 항목은 변경 동작이 필요 없다는 의미이며, 인접 차선 허가를 임의 승인한 것이 아니다. 실제 변경 상태에서는 양방향 지역 허가와 corridor가 필요하다. ROS 이름/hash는 보안 서명이나 외부 노드에 대한 인증 수단은 아니다.

차량 반길이 2.9m·반폭 1.4m와 기존 장애물 팽창/안전 여유, 실제 외곽 충돌 검사를 유지한다. 반발력과 기존 APF 비용은 수정하지 않았다. 픽셀 경계를 검증 없이 미터 경계로 사용하지 않는다. 원래 Planning의 traffic/corner/drive lease/속도 제한을 APF가 높이거나 무시하지 않는다. APF cap은 최종 속도를 낮추는 방향으로만 작용하며 상한은 3km/h다. 저속 소요시간에 맞는 기존 점유 예측 horizon 조건도 유지한다.

## STOP이 기존 Control에 전달되는 방식

APF 실패 시 Planning은 같은 기존 입력에 다음을 발행한다:

- `/planning/local_path`: 빈 `nav_msgs/msg/Path`.
- `/planning/target_speed`: `std_msgs/msg/Float32(data=0.0)`.

기존 Control의 변경하지 않은 `control_loop()`가 이 입력으로 `publish_safe_stop()`을 실행한다: longl_cmd_type=1, accel=0, brake=0.8, front/rear steer=0. 별도 CtrlCmd publisher나 출력 게이트는 없다.

후보 만료·세션 변경·원래 route/map 변경·센서/점유 실패·허가 상실·장애물 소실·원래 Planning 미준비·drive lease 만료·수동 disable·비상정지는 재개 불가능한 STOP이다. Controller 자체의 기존 입력 watchdog 0.6초도 그대로 유지된다. Planning 프로세스 자체가 멈추는 경우에는 이 기존 Control watchdog이 정지한다. 정상 Planning 종료 시에는 context가 살아 있을 때 0속도·빈 경로를 전송한다.

## 빌드와 SHADOW 실행

운영 설치를 덮어쓰지 않는 별도 overlay 빌드다. 다음은 컨테이너 안에서 실행한다:

```bash
docker exec -it edgenode-autonomous-1 bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
colcon --log-base /workspace/local_data/apf_planning_integration/build_logs build \
  --base-paths /workspace/ros2_ws/src/edgenode_planning /workspace/ros2_ws/src/edgenode_perception \
  --packages-select edgenode_planning edgenode_perception \
  --build-base /workspace/local_data/apf_planning_integration/build \
  --install-base /workspace/local_data/apf_planning_integration/install \
  --symlink-install
source /workspace/local_data/apf_planning_integration/install/setup.bash
ros2 launch edgenode_perception apf_planning_integration.launch.py
```

기본값은 `apply_to_existing_control=false`. 모든 새 Planning 출력은 `/shadow/apf_integration/*`이고, 새 Control은 없다. 실제 운영 Control의 구독 입력과 `/ctrl_cmd`에는 연결하지 않는다.

```bash
ros2 topic echo /shadow/apf_integration/apf_status
ros2 topic echo /shadow/apf_integration/apf_provider_status
```

RViz map frame에서 `reference_local_path`, `apf_candidate_left`, `apf_candidate_right`, `apf_selected_preview`, `apf_selected_path`를 `/shadow/apf_integration/` 아래에서 표시한다. `local_path`는 SHADOW에서는 항상 비어 있고 `target_speed`는 항상 0이다. `selected_preview`/`selected_path`는 검토용이다.

`map_dir`, `evidence_path`, `camera_calibration_path`, `fusion_topic`, `occupancy_topic`, `record_dir` 인수를 지원한다. 기존 REAL_REVIEWED 교정·지도 증거와 검증된 점유 producer 계약을 재사용한다. TEMPLATE_UNVERIFIED 파일이나 false를 일괄 true로 바꾼 파일로 시험을 진행하지 않는다. YOLO/LiDAR/OpenCV/점유 producer는 기존 것을 입력으로 사용하며 이 launch가 임의로 운영 인식 노드를 재시작하지 않는다.

## 기존 Control에 적용하는 명령과 조건

**현재는 적용하지 않았다.** 실제 적용은 검증된 센서/차선/지도/점유가 준비되고, 사용자 관리하에 기존 Planning만 안전하게 인계된 뒤 가능하다. Control은 장애물마다 교체하지 않고 동일 인스턴스를 계속 유지한다. Control·Localization을 포함한 전체 bringup을 임의 종료하는 방식은 사용하지 않는다.

실제 적용 launch는 새 출력을 생성하기 전에 다음을 확인하고, 실패하면 노드를 하나도 생성하지 않는다:

1. 기존 `/control_node`가 `/ctrl_cmd`의 유일한 발행자.
2. 그 Control의 실제 구독과 파라미터가 `/planning/local_path`, `/planning/target_speed` 및 `/ctrl_cmd`와 일치.
3. 이전 Planning의 `/planning/local_path`, `target_speed`, `global_path` 발행자는 인계가 완료되어 0개. 새 통합 Planning이 이 토픽들의 단일 발행자가 된다.
4. 실제 MORAI 소비자·단일 위치/차량 상태 소스. `morai_simulator=MORAI_SIMULATION` 명시.

입력·승인 검증을 마친 뒤의 명령 형식:

```bash
ros2 launch edgenode_perception apf_planning_integration.launch.py \
  apply_to_existing_control:=true morai_simulator:=MORAI_SIMULATION \
  map_dir:=/workspace/local_data/kcity_mgeo \
  evidence_path:=/실제로_검토된/지도차선증거.json \
  camera_calibration_path:=/실제로_검토된/차선교정.json
```

위 파일 이름은 실제 검토된 파일로 대체해야 한다. launch 후에도 `enable_drive=false`로 시작한다. `/planning/apf_status`와 `apf_provider_status`에서 NORMAL 또는 안전한 후보의 승인 및 실제 단일 Control을 확인한 후에만 수동 요청한다:

```bash
ros2 param set /planning_node enable_drive true
```

이것은 Control 전환이 아니다. 기존 Control이 같은 입력을 계속 구독하며, 원래 Planning의 속도/drive lease 조건과 APF 조건이 모두 충족될 때만 속도가 양수가 된다. 실제 적용 모드에서도 후보 미승인·AVOIDANCE_CHECK·STOP이면 빈 경로와 0속도다.

확인:

```bash
ros2 topic info /ctrl_cmd --verbose
ros2 topic echo /planning/apf_status
ros2 topic echo /planning/apf_provider_status
ros2 topic echo /control/steering_diagnostics
ros2 topic echo /ego_vehicle_status
```

MORAI-only 검사에서는 `/ctrl_cmd` 소비자가 MoraiSimNode 하나여야 한다. 이 토픽을 직접 echo/bag하는 추가 구독도 보수적인 검사에 걸릴 수 있으므로 상태·조향 진단·차량 상태를 사용한다.

## 정지와 복귀

실제 적용 시 비상정지(Planning에 요청하며 Control이 정지 명령을 발행):

```bash
ros2 topic pub --once /planning/apf_emergency_stop std_msgs/msg/Bool '{data: true}'
```

수동 비활성화:

```bash
ros2 param set /planning_node enable_drive false
```

이미 요청된 운행을 끄면 STOP을 latch하며 다시 true로 해제하지 않는다. SHADOW 시험의 정지는 같은 suffix를 `/shadow/apf_integration/` 아래에 사용한다. 실제 적용에서 SHADOW로 돌아갈 때도 먼저 정지·실제 차량 정지 확인 후 Planning 인계를 사용자 관리하에 수행한다. 코드가 운영 Control을 종료하거나 재시작하지 않는다.

## 실제 K-City 검증

최종 실제 관측: `local_data/apf_planning_integration/live_final_verified/`.

- 입력: 실제 K-City 위치와 경로. 기존 운영 Planning의 DDS GID는 시험 전·중·후 동일했다.
- 새 통합 경로/속도 출력은 SHADOW 토픽뿐이다. 최종 Path 메시지 140개 모두 빈 경로, 속도 메시지 140개 모두 0이었다. 원래 참조 경로는 139개 관측됐고 모두 비어 있지 않았다. 이 개수는 정확도가 아니다.
- 시험용 `/apf_planning_shadow`의 enable_drive만 true→false→true로 요청했다. 실제 운영 노드 파라미터는 변경하지 않았다. 승인 불충분에 따른 STOP 이후 재요청에도 STOP이 유지됐다.
- 교정, 융합, 차선 관측/지도 정합, 점유, 차량 모델 증거가 없거나 미검증이라 승인되지 않았다. provider 검증 flag는 false로 남았다.
- **이번 관측에서 실제 `/ctrl_cmd` 발행자는 0개**였다. 따라서 현재 기존 Control 하나가 실행 중이라는 조건도 충족되지 않았다. 이전 실험의 2개 관측을 현재 상태로 재사용하지 않았다. 코드가 기존 Control을 종료하거나 대신 시작하지 않았다.
- 실제 적용 옵션은 기존 Planning이 여전히 발행 중이고 Control이 미확인이라는 사유로 **출력 노드 생성 전에 거부**됐다. `apply_preflight.json/.log`에 보존했다.
- 실제 단일 명령 발행자 및 실제 차량의 회피/복귀 성공은 아직 미검증이다. 이를 합성 성공으로 대체하지 않는다.

## 합성 및 회귀 검증

합성 자료는 실제 센서나 승인 파일로 발행하지 않았다.

- 무장애 NORMAL → AVOIDANCE_CHECK → LANE_CHANGE_OUT → ADJACENT_LANE_FOLLOW → LANE_RETURN → NORMAL 전체 순서.
- 실제 원본 snapshot 불변, 복귀 허가 상실·트랙 소실·충돌/곡률 실패·계약 변조·stale·provider 재시작의 terminal STOP.
- 기존 `ControlNode` 한 인스턴스의 실제 경로/속도 콜백과 `control_loop()`에 정상·회피·STOP 입력을 순서대로 전달. 같은 Pure Pursuit/PID가 정상·회피를 계산하고, 빈 경로/0속도에서 accel=0·brake=0.8·steer=0을 출력함을 확인했다. 명령은 메모리에서 가로채고 DDS domain 173을 사용했다. MORAI 실제 주행 시험이 아니다.
- 전체 회귀: 776개 테스트 + 379개 하위 검사 통과. 도메인 193을 요구하는 기존 통신 검사 4개도 별도로 모두 통과했다. 합계 780개 테스트와 379개 하위 검사 통과이며, 별도 결과는 `transport_tests.xml`에 보존한다.
- Control·Localization 보호 파일 54개의 hash가 동일하다. Pure Pursuit/PID와 기존 센서 인식 구현을 변경하지 않았다.

`tests.xml`, `control_chain_tests.xml`, `transport_tests.xml`, `protected_check.json`에서 증거를 확인한다.

## 수정 파일

추가:

- Planning `apf_path_selection.py`: 최종 경로 계약·한계·만료·terminal STOP 선택기.
- Perception `apf_planning_policy.py`, `apf_planning_provider_node.py`: 기존 APF/Frenet 검증 재사용 및 제안 전용 노드.
- `launch/apf_planning_integration.launch.py`: Control 없는 SHADOW/조건부 Planning 적용.
- `test_apf_path_selection.py`, `test_apf_control_integration.py`, `test_apf_planning_policy.py`.
- `tools/perception/check_apf_planning_integration.py` 및 이 문서.

수정:

- 기존 `planning_node.py`: 원래 참조 분리, APF 최종 경로/속도 선택, 정지 및 단일 Control/입력 소스 확인. 기존 비통합 기본 동작은 유지한다.
- `planning_fsm.py`: AVOIDANCE_CHECK의 비모션 상태와 APF STOP 입력.
- Planning `package.xml`: NumPy/SciPy/MORAI 메시지 의존성.
- Perception `setup.py`: 경로 제안 노드 등록.
- 이전 `apf_drive_test.launch.py`, `apf_drive_runtime.py`, `apf_drive_command_gate_node.py`: 전용 controller 실행·gate 제어권 획득을 거부하도록 폐기.
- 이전 주행 가이드에 새 구조로 대체됐음을 표시.

## 실제 적용 전에 남은 조건

기존 Control 한 개의 실행과 실제 입력 구독 확인, 사용자 관리하의 Planning 단일 발행자 인계, 실제 정지 보행자 YOLO–LiDAR 융합/거리·속도 검증, 검증된 카메라·ground plane, 현재/인접 차선 ID와 지도 정합, 양방향 변경 허가, 주변 차선 점유와 충분한 예측 horizon, 실제 후미 통과·복귀 검증이 필요하다. 미관측 구간을 안전으로 채우거나 검증되지 않은 값을 true로 만들지 않았다. 수치 footprint/곡률 검사는 실제 차량 인증이나 연속 swept-volume/동역학 증명을 의미하지 않는다.
