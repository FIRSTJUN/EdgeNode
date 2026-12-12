# D79 입력 지연 진단 — 미완료 체크포인트

D는 미완료이며 E/F는 시작하지 않았다. 8MiB 설정 적용은 실제로 확인했지만, 정지 수신과 실제 추월 문제를 해결했다고 판정하지 않는다. 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 기준 D78 커밋은 `717ac766b1ad27b8b73c601aded91061fbb42c19`이며, 아래 변경은 D 전용 명시적 실행 선택이다. v61/A/B/C 완료 코드·프로필과 고정 센서는 보존했다.

## 확인한 실제 결과

사용자가 호스트 `net.core.rmem_max=8388608`을 적용했다. `rmem_default=212992`는 유지했다. D 전용 `config/s4_d/dds_receive_8m.xml`로 단일 스택을 기동하고, 실제 D 11개 프로세스의 수신 descriptor에서 `getsockopt(SO_RCVBUF)=16777216`을 기록했다. 같은 살아있는 inode의 NETLINK 소켓 진단과 일치했다. 별도 probe의 결과로 대체하지 않았다. native 감사 도구는 소켓 설정과 메시지를 변경하지 않으며 오류 반환을 보존한다. 실제 브레이크 actuator ACK도 통과했다.

| 정지 90초 비교 | 고유 source | 최대 source 간격 | READY | 새 고유 HOLD | 판정 |
| --- | ---: | ---: | ---: | ---: | --- |
| D78 SHM/UDP208 R3 |758|0.446초|100%|0|간격 실패·출발 안 함|
| D78 같은 설정 foreground R4 |750|0.425초|100%|0|간격 실패·출발 안 함|
| D78 8MiB High R1 |826|0.325초|100%|1|위치 정합 실패|
| D78 8MiB High R2 + 원본 진단 |802|0.329초|100%|0|정지 수신 통과|
| D79 8MiB High R1 |841|0.328초|100%|2|위치 정합·입력 timeout 실패|
| D79 8MiB Low R2 + 원본 진단 |810|0.332초|100%|1|source stale 실패|

기준은 최대 source 간격0.35초 이하·READY100%·새 HOLD0·실제 정지·브레이크·제어 발행자1개·actuator ACK다. READY100%만으로 통과하지 않는다. `last_hold_event.ros_ns`를 중복 제거해 새 HOLD를 센다. Low는 렌더링 품질만 바꾼 별도 진단이며 기존 High와 같은 조건의 8MiB 인과 비교가 아니다. Time Scale1·목표 FPS60·센서 설정은 유지했다. Low도 실패하여 High로 복원했다. 성공한 시험만 선택해 원인 수정이 완료됐다고 해석하지 않는다.

D78 R2 정지 통과 후 같은 실패 배치 A301 start5m/NPC25m, Ego20/NPC10km/h를 준비했다. `d78_8m_fixed_start5_npc25_k5_pass20_r1`은 출발 전 복구 admission에서 source 나이0.61937408초로 실패했다. 주행 활성화·추월 실행은 없었다. 원래 장면·실제 정지·주행 비활성 복원을 확인했으며 bag과 ray/CDR을 완전 무손실 보존했다. D78/D79 현재 지문으로 자격을 충족한 실제 추월은0개다. 역사적 D61 성공은 해당 지문에서만 유효하다.

## D79 변경과 한계

`serialized_perception.py`가 기존 보정된 Main/Roof detector를 상속한다. 원본 pose와 원본 IMU CDR callback을 단일 mutually exclusive 실행 그룹에 두고, cloud 처리 직전 DDS 큐에 실제 도착한 입력을 순서대로 drain한다. 검출 기하·필터·원본 quaternion·source 순서·PoseHistory0.25초·pair 대기0.25초·source0.5/0.6초 안전 한도는 유지한다. 가상 pose나 새 수신 시각으로 source를 바꾸지 않는다.

D 전용 Launch의 `perception_input_scheduling:=serialized_drain`에서만 선택한다. 기본값 `independent`와 기본 Launch의 동작은 보존한다. 기존 보정·변환·native 계산 관련19개 파일은 byte가 같으며 `d79-preserved-calibration-files-r1.json`을 따른다. 이 실행 순서 변경만으로 원본 센서 공백을 해결하지 못했으므로 최종 검증 프로필로 승격하지 않았다.

High R1에서는 IMU0.279/0.277초 경고와 HOLD를 관측했다. Low R2의 독립 원본 bag에서 IMU와 Odometry의 동일 source 간격0.294초, GPS0.426초, Ego0.215초를 확인했다. 후방 검출은 해당 구간에서 `LOCALIZATION_UNAVAILABLE`을 기록했다. 완성 추적 프레임 발행 공백은 약0.527초였고 Planning은 마지막 사용 source 나이0.624025389초에서 정상 안전 정지했다. 원본 수신·위치 정합·완성 프레임 지연이 연결되어 있으며, 이를 Lattice 경로 생성 실패나 buffer 적용 실패로 단정하지 않는다. 발행자 내부 중단과 공통 전달 손실의 최종 구분에는 추가 원본 수신 비교가 필요하다.

세부 시각은 `d79-low-r2-hold-window-r1.json`, `d79-low-r2-original-source-gaps-r1.json`; 원본은 `d79_8m_low_r2_stationary_localization_diagnostic/bag/`다. 최소 수신90초에서도 주기적 공백이 남았다(IMU0.239초·전방0.296초·후방0.327초·GPS0.382초). 소켓 drop 증가가 없고 Ego 정지·브레이크 유지와 제어 발행자0개를 확인했다. 이는 D 처리 부하만으로 모든 공백을 설명할 수 없다는 근거이며 센서 발행자 내부 중단을 확정한 것은 아니다. 최소 수신 비교는 소유 D 스택을 안전 종료한 뒤 수행하며, 제어 발행자0개·차량 정지 상태에서 원본 센서 source와 수신 시각을 기록한다. 이는 D READY나 주행 자격 시험을 대신하지 않는다.

## 검사·빌드·고정 실행 자료

D79 집중140개·선정 전체785개 검사(156.48초), 2패키지 빌드가 통과했다. native 소켓 감사2개와 원본 drain3개가 포함된다. 초기 build 실패(중복 console entry 및 잘못된 cwd)는 로그를 남겼으며, 최종 빌드는 `/workspace/ros2_ws`에서 수행했다. 최종 로그는 `d79-focused-regression-r2.*`, `d79-selected-regression-r1.*`, `d79-build-r3.log`다. 이 검사는 실제 주행 완료를 대신하지 않는다.

실행 소스는 `d79_serialized_runtime_r1/edgenode_dynamic_overtake/`에 복사해 읽기 전용으로 고정했다. 실제 로드 경로·11개 process 소켓·파라미터·지문은 `d79-8m-r1-actual-getters-and-diagnostics.json`, `d79-8m-r1-ready.json`과 각 정지 결과의 before/after에 있다. D79 지문은 `0b07ddf175fc6550db55bd8ea984901a9ea335ccecaff007a3a972b6e1ba4c88`이다.

고정 소스·프로필·기동 자료는 `d79-frozen-runtime-and-profiles-r1.tar.gz`이며 SHA256은 `f7ef202b1c68a3c2a4dde1ac3424fc729fd4b1ac5fc2a49c69cecf86a3fa56b2`다. `d79-frozen-runtime-package-receipt-r1.json`과 `d79-frozen-source-manifest-r1.json`을 함께 보존한다. 임시 경로의 원본만 재현 근거로 삼지 않는다.

아래는 미완료 D79를 **주행 비활성**으로 재현하는 명령이다. 실행 중인 스택에 중복 실행하지 않는다. 소유 노드의 종료·제어 발행자0개를 확인한 뒤 사용한다. 주행 전에는 실제 source·소켓·ACK·90초 정지 기준을 모두 통과해야 한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d79_serialized_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_receive_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_receive_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_receive_8m.xml \
  perception_input_scheduling:=serialized_drain
```

실제 socket getter 감사를 재현할 때는 `launch-d79-8m-r1-disarmed.py`의 감사 라이브러리 환경을 추가한다. 완성 근거의 해시는 `docs/validation/s4_d_d79_checkpoint_evidence.json`을 따른다. 안전 종료 기록은 `d79-owned-stop-before-minimal-reception-r1.json`이다.

종료된 D 실패 자료 압축 교체는 사용자의 명시적 승인을 받은 범위에서만 수행했다. 각 원본 SHA·완전 복원 일치·압축본·복원 명령을 보존했다. v61/A/B/C 및 성공 D 증거는 제외했고, 복원 근거가 없는 D60/D62는 건너뛰었다. 영수증은 `d78-8m-storage-authorization-r1.json`, `d78-8m-authorized-failed-storage-r2.json`이다.

남은 완료 조건은 같은 최종 지문의 정지 수신 통과 후 실제3배치 추월·복귀·NORMAL18km/h 이상3초, 기대 추종, 정적 Lane/Offset/자연 복귀 실주행 회귀, 원본·후방ID·독립6종 안전 감사, 최종 보존과 D 완료 커밋이다. 이후에만 E, E 완료 후 F로 진행한다. 현재 커밋은 중간 보존이며 push하지 않는다.
