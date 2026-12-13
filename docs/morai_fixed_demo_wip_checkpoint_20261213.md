# MORAI 고정 시나리오 WIP 체크포인트 (2026-12-13)

> 상태: **WIP / 최종 실주행 검증 미완료**. 이 체크포인트를 완료본이나 시연 합격본으로 사용하지 않는다.

## 1. 기준선과 보존 상태

- 작업 브랜치: `demo/fixed-morai-scenario`
- 기본 주행 복원 기준: `bfb23a1b592f306f85920bd5f73328e7254774ca`
- 복원 확인 커밋: `953b0a1cf2335d2f273bd68365b2c3142cb4ae53`
- 보존 control 기준: `534dd5f5439be39fde49ee56c0c775452cc14bc3`
- 기본 주행 A의 PP, PID, 60/30km/h 속도 정책 및 조향 파라미터는 이 작업에서 변경하지 않았다.
- 기존 `control` 브랜치와 기존 stash는 변경하거나 삭제하지 않았다.
- 2026-12-13 종료 시 MORAI는 사용자가 종료했으며, 모든 ROS2 주행·경로 편집 노드와 ROS2 daemon도 종료했다.

## 2. 현재까지 보존한 결과

### Git에 포함된 재현 데이터

- K-City MGeo: `local_data/kcity_mgeo/{global_info.json,link_set.json,node_set.json}`
- 기본 미션: `local_data/kcity_routes/kcity_demo_route.yaml`
- 통합 글로벌 경로: `config/morai_fixed_demo/global_path.json`
- 통합 manifest: `config/morai_fixed_demo/scenario_manifest.json`
- v61 정적 성공 원본 요약: `config/morai_fixed_demo/source_records/v61_static_run.json`
- 정적 고정 경로 4개: `config/morai_fixed_demo/paths/static_*.json`
- Phase D 고정 추월 경로 3개: `config/morai_fixed_demo/paths/d_case_*.json`
- Phase F 혼합 교통 경로 2개: `config/morai_fixed_demo/paths/f_dynamic_mixed_*.json`
- 자산 재생성 도구: `tools/build_morai_fixed_demo_assets.py`
- 시나리오 배치/실행 도구: `tools/morai_fixed_demo.py`
- MORAI gRPC 동적 클라이언트와 고정 의존성 설치 도구:
  `tools/edgenode_morai_grpc_client.py`, `tools/setup_morai_grpc_dependency.sh`

지도, 경로, manifest를 합친 신규 시나리오 자산은 약 980KB이며 rosbag, 빌드 결과물, 대용량 주행 로그는 포함하지 않는다.

### 구현된 WIP 기능

- 고정 manifest의 정적 차량 배치 및 소유 actor 정리
- 과거 기록 경로의 사전 검증·캐시·고정 경로 선택
- 정적 회피 진입, 유지, 복귀 및 정상 경로 handoff 연결
- Phase D/F 기록 배치와 실행 인자를 현재 실행기에 보존
- 통합 시연에서는 Phase F 배치와 5m로 겹치는 `static_4`를 제외하도록 명시
- 장애물/추월 경로가 활성화되지 않은 상태에서는 보존된 A 정상 경로를 사용

부분 실주행 `local_data/fixed_demo_final_20261213_25`에서는 정적 장애물 1~3에 대해
`AVOID_ENTRY → AVOID_HOLD → RETURN → NORMAL` 전환, 충돌 0회, 최대 경로 오차 약 0.348m가 관찰됐다.
다만 목적지까지 주행하지 않았고 동적 추월을 포함하지 않았으므로 최종 검증으로 인정하지 않는다.
해당 디렉터리는 로컬 경량 증거이며 이 체크포인트 커밋에는 포함하지 않는다.

## 3. 미완료 사항

- 동일 실행에서 정적 회피, 동적 추월, 복귀, 재가속, 목적지 도착까지 완료하는 전체 MORAI 주행
- Phase F r144 고정 추월의 현재 코드 연결 및 실제 물리 주행 합격
- 최종 배치의 연속적인 합법 차선 변경 가능 구간과 충분한 복귀 공간 재감사
- MORAI UI에서 저장·재로드 가능한 네이티브 시나리오 파일 확보
- 다른 PC의 MORAI ROS2 네트워크 연결을 포함한 end-to-end 재현 확인

따라서 `final_combined_demo`는 실행 후보 구성일 뿐 합격 시나리오가 아니다.

## 4. MORAI 네트워크 연결 문제

MORAI 종료 전 마지막 상태는 다음과 같았다.

- GPS, IMU, LiDAR 데이터: 수신 정상
- `/ego_vehicle_status`: MORAI publisher 0
- `/collision_data`: MORAI publisher 0
- `/multi_ego_setting`: MORAI subscriber 없음
- `/ctrl_cmd`: DDS subscriber는 존재했지만 ActorState의 실제 throttle/brake/steer에 반영되지 않음

gRPC `SetVehicleNetwork`는 성공을 반환하고 토픽 설정도 저장했지만 실행 중 ROS2 endpoint를 다시 생성하지 않았다.
SDK `ControlVehicle`로 ROS 명령을 우회 전달하는 방식은 “SDK로 Ego를 움직이지 않는다”는 조건 때문에 구현하지 않았다.

다음 MORAI 실행에서는 UI의 `Edit → Network Settings`에서 아래 연결을 먼저 Apply/Connect한다.

- Ego Network
  - `MoraiInfoPublisher` → `/ego_vehicle_status`
  - `MoraiCmdController` → `/ctrl_cmd`
  - 중복 `ERPv2CmdController`는 비활성화
- Simulator Network
  - `MultiEgoTransformHandler` → `/multi_ego_setting`
  - Collision Data → `/collision_data`

출발 전 필수 확인값은 다음과 같다.

- `/ego_vehicle_status`: publisher 1
- `/collision_data`: publisher 1
- `/multi_ego_setting`: MORAI와 localization subscriber 확인
- `/ctrl_cmd`: 제어 publisher 1, MORAI subscriber 1
- 정지 명령의 brake/steer가 실제 ActorState에 반영됨

하나라도 만족하지 않으면 drive를 활성화하지 않는다.

## 5. 다음 배치의 차선 합법성 규칙

다음 작업에서는 링크에 인접 차선 포인터가 있다는 사실만으로 배치를 승인하지 않는다. 다음 조건을 모두 지도에서 확인해야 한다.

1. 회피 진입 전부터 합법적인 인접 차선이 연속적으로 존재한다.
2. 진입 및 복귀 구간에 차선 변경 금지선, 교차로 내부, 단일 차선 병목이 없다.
3. 장애물 뒤에 차체 길이와 8m 동적 복귀 간격을 만족할 복귀 공간이 있다.
4. 정적 장애물, 추월 대상, staging 차량의 경로와 배치 반경이 서로 겹치지 않는다.
5. 실제 최신 점유와 차량 간격을 확인하며 시간/좌표만으로 복귀를 강제하지 않는다.

| 기록 배치 | MGeo 인접 차선 정보 | 다음 작업 처리 |
|---|---|---|
| `static_1` A219BS010656:16 | 좌측 A219BS010658 | 연속 진입·복귀 구간과 차선 표시를 재확인하기 전까지 임시 배치 |
| `static_2` A219BS010404:53.666 | 좌측 010403, 우측 010405 | 양방향 후보 중 합법 차선 하나와 복귀 공간을 실제 지도에서 재확인 |
| `static_3` A219BS010632:42 | 우측 A219BS010633 | 단일 방향 회피의 진입 길이와 복귀 길이를 재확인 |
| `static_4` A219BS010301:50 | 좌측 010302, 우측 010323 | Phase F 추가 차량 staging과 약 5m 중복. 통합 시연에서 제외된 상태이며 다음 작업에서 반드시 재배치 |
| Phase D Case 1~3, 010311/010310/010312 | 각 링크에 좌·우 인접 차선 존재 | 세 독립 성공 시나리오를 동시에 배치하지 않는다. 연속 합법 구간을 다시 확인한 뒤 하나만 선택 |
| Phase F r144, 010310 + staging 010301 + additional 010312 | 링크 수준 인접 차선 존재 | `static_4`와 함께 사용 금지. 후방 교통과 8m 복귀 간격을 실시간 검증 |
| Phase E 두 기록 | 원본에 링크·차종·yaw·offset·경로가 없음 | 임의 복원 금지. 원본 배치를 찾고 차선 합법성을 확인하기 전까지 실행 대상에서 제외 |

Phase B의 7개 성공 기록은 provenance로만 보존한다. 과거 `execution_argv`의 `--record-bag`는 기록 당시 인자이며 다음 작업에서 실행하지 않는다.

## 6. 다음 작업 순서

1. MORAI를 사용자가 직접 실행하고 K-City, 센서, ROS2 네트워크 설정을 로드한다.
2. 네 개 필수 ROS2 endpoint와 실제 액추에이터 반영을 확인한다.
3. A는 변경하지 않은 채 drive 비활성 상태로 S4 F 통합 스택을 실행한다.
4. 지도상 차선 변경 허용 구간을 확인하고 `static_4`를 재배치하거나 계속 제외한다.
5. 정적 1~3의 배치·회피·복귀를 확인한다.
6. Phase F r144 차량을 배치하고 추월·실차 간격 기반 복귀·재가속을 확인한다.
7. 동일 구성으로 목적지까지 전체 주행하며 충돌 0을 확인한다.
8. 성공한 실제 MORAI 시나리오와 manifest 좌표가 일치하는지 확인한 뒤에만 완료 커밋을 만든다.

## 7. 재현 명령어

저장소는 Dev Container의 `/workspace`에 둔다는 전제다.

```bash
cd /workspace
git switch demo/fixed-morai-scenario
bash tools/setup_morai_grpc_dependency.sh
```

Python 의존성이 없다면 한 번 설치한다.

```bash
python3 -m pip install --user grpcio protobuf
```

필요 패키지만 빌드한다.

```bash
source /opt/ros/humble/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install --packages-select \
  edgenode_static20_experiment edgenode_dynamic_overtake edgenode_bringup
```

터미널 1 — drive 비활성 통합 스택:

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_f_mixed_traffic.launch.py \
  enable_drive:=false \
  phase_b_normal_tracking_clearance_enabled:=false \
  fixed_static_scenario_manifest:=/workspace/config/morai_fixed_demo/scenario_manifest.json
```

터미널 2 — 네트워크 endpoint 확인:

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 topic info /ego_vehicle_status
ros2 topic info /collision_data
ros2 topic info /multi_ego_setting
ros2 topic info /ctrl_cmd
```

터미널 2 — 배치만 준비·확인:

```bash
cd /workspace
python3 tools/morai_fixed_demo.py prepare --profile combined
python3 tools/morai_fixed_demo.py status --profile combined
```

터미널 2 — 위 필수 조건과 배치 합법성을 확인한 뒤 전체 WIP 시연 실행:

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
python3 -u tools/morai_fixed_demo.py run-combined \
  --output local_data/fixed_demo_combined_YYYYMMDD_NN
```

중지는 시연 실행 터미널에서 `Ctrl-C`, 이어서 launch 터미널에서 `Ctrl-C` 순서로 수행한다. MORAI SDK를 Ego 주행 제어에 사용하지 않는다.
