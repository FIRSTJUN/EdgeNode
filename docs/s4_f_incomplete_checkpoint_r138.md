# Phase F r138 미완료 체크포인트와 수동 운용

> 이 문서는 당시의 미완료 중단 상태를 보존한다. Phase F는 이후 r143/r144로
> 완료했으며 현재 판정은 [Phase F 완료 기록](s4_f_mixed_traffic.md)을 따른다.

## 체크포인트 상태

2026-11-29 UTC 기준 Phase F는 **미완료**다. 이 체크포인트를 F 완료 또는
`NORMAL -> ENTRY -> HOLD -> RETURN -> NORMAL` 성공 근거로 사용하지 않는다.
기준 커밋은 Phase D `3a3711b`, A~D 성능 최적화 `2354cf8`, Phase E 완료
`9c71682`이며, 그 뒤의 현재 작업 트리와 r138 결과를 그대로 보존한다.

r138은 `f_dynamic_mixed_r138_prediction_split_bridge_offset095` 조건에서
`NORMAL -> AVOID_ENTRY -> AVOID_HOLD -> RETURN -> BLOCKED`까지 진행했다.
최고 실제 속도는 57.321315 km/h, 제어 경로 최대 오차는 0.0953914 m였다.
60 km/h 후방 교통 속도 경계, 고속 NORMAL, 상황 감속 및 추가 이동 차량 추적
조건은 통과했다. RETURN의 현재 공분산 포함 간격 커밋 근거
`COMMITTED_CURRENT_COVARIANCE_ENCLOSED_RETURN_GAP`도 생성됐지만, 이미 통과한
선행 차량의 추적 identity가 잠시 끊기며 `D_LIVE_D_TRAFFIC_TRACK_STALE`로 안전
정지했다. 따라서 복귀 뒤 NORMAL 재개와 반복 재현성은 아직 증명되지 않았다.

시험 종료 시 ROS 정지와 실제 정지가 모두 확인됐고 r138 기록의 실제 브레이크는
0.8이었다. 개발 중단 시점에도 `enable_drive=false`, 실제 속도는 사실상 0,
실제 브레이크 0.65를 확인한 뒤 소유 Launch PID 585875만 종료했다.
`/ctrl_cmd` 발행자는 1개에서 0개가 됐으며 MORAI와 Docker에는 종료 신호를 보내지
않았다. 최소 개발 기록은 아래 로컬 경로에 그대로 있으며 Git에는 대용량 원본을
추가하지 않는다.

```text
/workspace/local_data/s4_f_mixed_traffic_20261129/
  f_dynamic_mixed_r138_prediction_split_bridge_offset095/
```

현재 소스에는 r138까지 사용한 missed-alias/prediction split 처리와 0.95 m 평행
offset이 포함돼 있다. 또한 r138 뒤에 작성한
`_phase_f_return_prediction_tracks()`와 해당 집중 테스트가 포함돼 있으나, 사용자
중단 요청에 따라 이 마지막 변경은 테스트·빌드·MORAI 실주행을 하지 않았다.
다음 F 재개 시 이 부분부터 검증해야 한다.

## 공통 ROS2 환경

아래 명령은 Dev Container의 새 터미널마다 먼저 실행한다. 기존 주행 Launch가
있을 때는 새 Launch를 겹쳐 실행하지 않는다. `RMW_FASTRTPS_USE_QOS_FROM_XML`은
설정하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export FASTDDS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1

ros2 node list
ros2 topic info /ctrl_cmd --verbose
```

## 전체 A~F 통합 노드 실행

현재 A~F 통합 진입점은 아래 F Launch다. F는 위와 같이 미완료이므로 사용자가
직접 감시하며 운용한다. 이 명령은 정지 상태로 시작하고 SDK 제어를 사용하지 않는다.

```bash
taskset -c 4,5,6,7,12,13,14,15 nice -n 5 \
  ros2 launch edgenode_bringup s4_f_mixed_traffic.launch.py \
  enable_drive:=false \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml
```

Launch 터미널은 유지한다. 다른 터미널에서 `/ctrl_cmd` 발행자가 정확히 1개인지,
센서가 READY이고 지도 매칭이 MATCHED인지 확인한다.

```bash
ros2 topic info /ctrl_cmd --verbose
python3 tools/morai_drive.py status
```

## Global Path 표시와 활성화

F 프로필에는 기존 18-waypoint 경로와 시작 링크가 들어 있어 Planning이 Global
Path를 생성한다. RViz의 편집 경로를 불러오거나 현재 저장 경로를 다시 적용하려면
별도 터미널에서 Route Editor/Planning Visualization을 한 번만 실행한다.

```bash
ros2 launch edgenode_planning route_editor.launch.py use_rviz:=false
```

다른 터미널에서 정지·주행 비활성 상태를 확인한 뒤 경로를 불러오고 활성화한다.
`activate`는 `enable_drive=false`를 원자적으로 유지한다. `success: true`와 RViz의
Global Path를 확인한 뒤에만 출발한다.

```bash
ros2 param set /planning_node enable_drive false
ros2 param set /route_editor_node route_name kcity_demo_route
ros2 service call /route_editor/load std_srvs/srv/Trigger '{}'
ros2 service call /route_editor/activate std_srvs/srv/Trigger '{}'
python3 tools/morai_drive.py status
```

## 자율주행 시작과 정지

아래는 ROS2 파라미터와 기존 ROS 상태 감시만 사용한다. 자동 시험기 및 MORAI SDK
Ego 제어를 호출하지 않는다.

```bash
# 시작
ros2 param set /planning_node drive_duration_sec 3600.0
ros2 param set /planning_node enable_drive true

# 주행 상태 감시(선택)
python3 tools/morai_drive.py watch --seconds 600

# 정지: ROS 정지 명령 후 신선한 속도/목표/제어 상태를 확인
python3 tools/morai_drive.py stop
ros2 param get /planning_node enable_drive
python3 tools/morai_drive.py status
```

`stop_confirmed: true`, 실제 수신 속도 0.2 km/h 미만, 목표 속도 0, 가속 0,
브레이크 0.6 이상을 확인한 뒤에만 자신이 실행한 Launch 터미널에서 `Ctrl+C`로
ROS 노드를 종료한다. MORAI Launcher/Simulator나 Docker는 종료하지 않는다.

## RViz 실행

Ubuntu 호스트의 새 터미널에서 기존 GUI 환경을 사용한다.

```bash
cd '/home/a/프프/EdgeNode'
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rviz2 -d "$PWD/ros2_ws/src/edgenode_planning/rviz/kcity_route_editor.rviz"
```

Fixed Frame은 `map`이다. Route Editor Launch를 이미 실행했다면
`route_editor_node`와 `planning_visualization_node`를 따로 중복 실행하지 않는다.

## 정적 회피와 동적 추월 독립 실행

통합 F, 정적 B, 동적 D Launch는 **동시에 실행하지 않는다**. 현재 Launch를 위의
정지 절차로 정지·종료하고 `/ctrl_cmd` 발행자 0개를 확인한 뒤 하나만 선택한다.

정적 장애물 회피(B, 20 km/h):

```bash
ros2 launch edgenode_bringup s4_b_static20.launch.py enable_drive:=false
```

동적 추월(D, 20 km/h):

```bash
taskset -c 4,5,6,7,12,13,14,15 nice -n 5 \
  ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml
```

각 Launch 뒤에는 위의 Global Path 활성화, 시작, 정지 순서를 동일하게 사용한다.
장애물과 NPC는 사용자가 MORAI UI에서 직접 배치·운전한다. 다음 자동 시험기와 SDK
배치/제어 도구는 수동 운용에 사용하지 않는다.

```text
tools/s4_d_morai_overtake_trial.py
tools/s4_morai_generalized_trial.py
MORAI Actor SDK의 SetTransform/ControlVehicle/SetVehicleGear
```
