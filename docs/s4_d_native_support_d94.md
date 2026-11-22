# D94 관측 외곽 계산과 진입 준비 — 실제 검증 전, D 미완료

작업은 `s4-finish`의 미완료 D를 이어간다. 이전 기준은 `bf37e43`이며 [D93 실제 실패](s4_d_source_retry_d93.md)를 보존했다. 완료 v61/A/B/C 소스·프로필·지도·경로와 고정5센서를 유지한다. D 완료 전 E/F는 시작하지 않는다.

## 원인과 분리한 변경

D93의 실제 마지막 정지 직전에는 원시 LiDAR0.129초·IMU0.102초 이내로 새 시각이 들어왔지만 후방 ROI 처리 중앙값약106.5ms가 입력 주기와 비슷해 완성 결과가 지연됐다. 실제 원본 재처리 프로파일에서 외곽 방향별 지원값과 보조 평면 계산 비용을 확인했다. 단순 NumPy 묶음 초안은 절감 폭이 작아 실주행에 선택하지 않았다.

새 `native_support_bounds:=true`는 D의 직렬 입력 검출기 세 개에서만 선택한다. 기본값false는 기존 검출 계산을 유지한다. `_bounds_native.cpp`와 `native_support_bounds.py`는 모든 원본 포인트, 원래 hull 방향, 최소 크기0.05m·기존 수치 padding, 네 보조 평면과8정점 형식을 유지하면서 지원값 계산과 절단 연산을 옮긴다. 수치상 경쟁하는 최소 면적은 원래 NumPy 연산으로 다시 평가해 동률과 선택된 상자를 보존한다. 군집·지면 판정·ROI·점 수·중심·차량 모델·공분산·게이트를 바꾸지 않는다. 별도 모듈과 바이너리를 사용하며 기존 Perception 및 `_radius_native` 소스/바이너리는 변경하지 않는다. 새 native 소스·바이너리 SHA도 실행 지문에 포함한다.

D94 전용 Planning 프로필은 직선 진입 준비를6m에서4m로 선택한다. 기존4~8m 입력 범위 안의 선택이며 기본8m와 기존6m 프로필을 덮어쓰지 않는다. 생성 차선 전환 길이는 줄이지 않고, 현재 남은 준비 구간2.5m·PP·조향·횡가속도·경계·차체·시간 위험 검사를 유지한다. D93의 새 원본 재확인20ms와 정상 Global Path 미리보기12m, 차체 앞부분/0.5m의 원래 구간 내 복귀 제한도 유지한다. 준비 geometry의 명목 snapshot metadata도 같은 복귀 제한을 반영하도록 정정했다. 이는 실행 허가 조건 완화가 아니다.

센서 위치·각도·모델·개수·토픽·주기와 원본 CDR, source 진입0.5초/안전0.6초·보간0.25초·pair20ms·평행0.7m·실제 복귀8m·1.5m/s² 회피 횡가속도는 유지한다. Actor 정답을 Planning에 전달하지 않는다.

## 실제 원본 비교와 검증 범위

`tools/s4_d_native_bounds_shadow.py`로 D93 실제 주행 초반과 실패 직전의 세 ROI18시각을 비교했다. 모든 원본 포인트·군집 수·점 수·중심·선택 상자·지면 통계가 같고 최종 다각형 차이는약10⁻¹⁴m 이하다. 초반 계산 중앙값은 main49.16→36.90ms·rear50.13→36.01ms, 실패 직전은 main40.25→29.01ms·rear50.58→37.31ms였다. 이는 오프라인 검출 계산 시간이며 실제 전체 callback·센서 준비·추월 완료 성능으로 주장하지 않는다.

집중48검사1.97초와 두 패키지 빌드1.30초가 통과했다. 고정 전체987검사는164.45초에 통과했다. 실제 소켓·native 매핑·정지90초·동일 MORAI 배치는 각각 새 결과로 확인한다. 실제3배치 추월·복귀, 기대 추종, 정적 Lane/Offset/자연 복귀, 최종 안전 감사와 회귀까지 통과해야 D 완료 커밋을 만든다. 기존 Planning fixture61실패는 완료 코드와 동일한 Mock 문제로 분류한 기존 원본 근거를 유지하며 새 D 실패와 섞지 않는다.

## 보존과 실행

결과 루트 `/workspace/local_data/s4_d_fixed_sensor_20261120/`, 고정 실행본 `d94_native_support_runtime_r1/`, 지문 `430108a48169303bae72d50cbd91bd02d12759bdf94de5cee6785de160a19f89`다. 코드·두 native 바이너리·빌드 설정·Launch·프로필 묶음 SHA는 `cd753ffd4d973f67b34162975e7a6d43197e3d18a109827392943889583f81b8`이며 `d94-frozen-runtime-package-receipt-r1.json`에 복원 명령이 있다. 센서/보정/기존native19파일 SHA를 보존했다. 새 `.so`는 생성 파일로 Git에 무차별 추가하지 않고 고정 실행 묶음에 보존한다. 소스·빌드 설정은 Git으로 보존한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
colcon build --symlink-install --packages-select edgenode_dynamic_overtake edgenode_bringup \
  --base-paths /workspace/ros2_ws/src --build-base /workspace/ros2_ws/build \
  --install-base /workspace/ros2_ws/install
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d94_native_support_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_native_bounds_d94.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2 \
  native_support_bounds:=true
```

빌드·소스 변경 전 기존 주행 비활성·실제 정지와 소유스택 종료를 확인한다. 중복 실행하지 않는다. 준비 검사에서 세 검출기의 실제 `/proc/PID/maps`에 고정 native 라이브러리가 매핑됐는지, 실제 파라미터·지문·11프로세스 소켓16MiB·큐2·브레이크 ACK·단일 제어를 확인한다. 정지90초가 실패하면 출발하지 않는다. 미해결 D 원본은 유지한다. D 완료 후 사용 완료 원본 삭제와 E→F→통합을 순서대로 진행하며 push는 하지 않는다.

## 첫 실제 시험과 제어 반영 실패

`d94_native_fixed_start5_npc25_k5_pass20_r1/`은 추월 성공이 아니다. 정지90초는852개 source·최대0.326초·READY100%·새 HOLD0건으로 통과했으나, 시험 최고속도는 약0.0000162km/h였다. 양의 목표속도 표본834개에서 가속 명령이 관측됐어도 실제 출발은 확인되지 않았다. 마지막 `D_SOURCE_EGO_SPEED_UNPAIRED`는 별도 추적 입력 정합 문제이며 이 값만으로 미출발 전체 원인을 설명하지 않는다. 종료 후 장면 복원도 최종 검사에 실패했다.

추가 확인에서 ROS는 가속0·브레이크0.8을 발행하고 MORAI 구독자가 존재했지만 실제 MORAI 브레이크는0이었다. 원래 위치로 옮긴 차량도 이후 이동했다. P단과 직접 API 브레이크1로 정지를 확보했다. AUTO 모드 재지정만으로는 복구되지 않았고, 고정 센서·모델·토픽을 변경하지 않은 채 MORAI의 기존 ROS2 제어 연결을 끊고 다시 연결하자 실제 브레이크0.8이12회 연속 반영됐다. 연결 표시와 실제 명령 반영 실패를 구분한다. MORAI 내부에서 제어 수신이 멎은 원인까지 확정한 것은 아니다.

소유 스택 종료 후 제어 발행자0개를 확인했다. 사용자 원래 장면은 위치오차0.00332m·방향오차0.01505도로 복원했으며 실제 브레이크0.8과 정지를 확인했다. `SetTransform` 후 기어는D로 관측됐다. 원본 실패 결과를 수정하지 않고 별도 복원 영수증에 기록했다.

근거는 결과 루트의 `d94-parked-actuator-and-dds-endpoints-r2.json`, `d94-full-control-wire-command-r1.json`, `d94-auto-control-mode-reassert-stationary-r1.json`, `d94-same-ros2-network-reconnect-actuator-r1.json`, `d94-owned-stop-after-control-reconnect-r1.json`, `d94-original-user-scene-restoration-after-reconnect-r2.json`과 화면 기록이다. 첫 시험의 독립 감사는 동적 완료·추적·ray 전달 검사 실패를 포함하며 성공으로 집계하지 않는다. 미해결 원본은 삭제하지 않는다.

D 전용 시험 관측기에 명시적 `--verify-actual-actuator`를 추가했다. 출발 전 실제 정지와 브레이크 ACK를 요구하고, 주행 중 실제 가속·브레이크를0.2초 간격으로 기록한다. 안정된 명령과 실제 입력의 지속 불일치가 있으면 시험을 실패시킨다. 정지 뒤 실제 브레이크 ACK가 없으면 API 제동과 정지를 별도로 확인하고 실패를 보존한다. Planning 입력·센서 안전 기준·주행 알고리즘을 변경하지 않았다. 관련 검사6개가 통과했다. 같은 D94 실행 지문으로 재연결 후 정지·실제 제어 반영·동일 배치를 다시 검증할 예정이며 D는 미완료다.

## 재접속 후 상태 정정

재접속 후 정지90초는 최대0.353초, 계층 진단은 결합 최대0.402초로 각각 기준 미달이었다. 이후 무선 인터페이스149와 실행 소켓의 이전 주소51 불일치를 확인했다. 고정 센서 원본을 다시 저장한 SHA는 기존 기준과 정확히 같았다. MORAI 통신 모듈 초기화를 위한 재시작 뒤 런처 로그인이 필요하다. D 스택은 종료 상태이며 실제 주행을 추가하지 않았다. 추적1159개 중1156개 READY와 종료 시 원시 Ego0.369초 보간 불가 구간을 확인했으므로, 미출발을 추적 구조 오류로 단정하지 않는다. 현재 상태와 원본 근거는 [D94 통신 복구 기록](s4_d_transport_recovery_d94.md)이 우선한다.
