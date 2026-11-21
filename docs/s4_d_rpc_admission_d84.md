# D84 서비스 응답 지연 수정 — 실제 동일 배치 실패, 미완료

최신 실제 결과: 정지90초(852source/최대0.283초/READY100%/새HOLD0) 이후 동일 A301 start5/NPC25/K5/선행10·Ego20km/h 배치를 주행했다. 최고20.820428km/h였으나 동적 진입·추월·복귀는0회다. `D_PREDICTED_TRAFFIC_CONFLICT`로 진입을 거절했고 약15초부터 잔류 정적 표면에 따른 NORMAL 안전 속도 제한·정지가 발생했다. 그 뒤25.4초에 저장 공간 감시가 관측기를 중단했다. 기능 실패가 저장 공간 중단보다 먼저 발생했으므로 디스크 문제만으로 설명하지 않는다. `d84_udp8m_fixed_start5_npc25_k5_pass20_r1/`의 원본 summary(error=`KeyboardInterrupt`), finalized samples, 독립 감사와 복원 기록을 따른다. 실제 움직이는 NPC의 시간별 clearance 최솟값은11.3324m이며, 고정 spawn box를 사용한 정적 감사의0m 값을 실제 이동 차량 접촉으로 해석하지 않는다. 무장 중 새 sensor HOLD와6종 안전 사건은0이지만 D 성공은 아니다. 실제 정지·주행 비활성·장면/임무 복구·bag 종료0을 확인하고 소유 스택을 종료했다. 다음 D85 실험은 [원인·설계·증거](s4_d_reported_motion_d85.md)로 분리한다. 아래 개발·진단 기록은 당시 범위를 보존한다.

D84는 D83에서 관측한 서비스 실행 순서 문제를 수정하는 명시적 D 실험이다. D는 미완료이고 E/F는 시작하지 않았다. v61/A/B/C 완료 코드·프로필, 사용자 고정 센서, 기존 지도·경로, source 0.5/0.6초와 차체·경계·조향·횡가속도·복귀 간격 기준을 유지한다.

## 원본 결과가 말하는 범위

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. D83의 정지90초 R2는 848source, 최대 간격0.285초, READY100%, 새HOLD0으로 통과했다. 같은 지문으로 시도한 실제 배치 `d83_udp8m_fixed_start5_npc25_k5_pass20_r1`은 활성/정지 서비스 ACK가 각각15초를 초과해 중단됐다. bag 종료 뒤 활성 요청이 늦게 적용되어 NORMAL_DRIVE→READY가 기록됐으므로, 출발하지 않았다고 확정하거나 유효한 추월 시험으로 세지 않는다. 원본 summary와 로그를 수정하지 않았다.

`d84-d83-pending-rpc-planning-continued-r1.json`은 그 원본 bag에서 요청 대기 약30초 동안 Planning 진단192회, local path193회, 센서 상태723회가 계속 발행된 것을 확인했다. Planning 검증 중앙값71.13ms, 최대167.84ms이고 local path 최대 수신 간격0.2503초였다. 따라서 단일40초 계산 정지와는 구분된다. 원본 bag의 최고 Ego 속도는0.000031km/h였지만 bag 종료 뒤 순간 동작은 완전 관측됐다고 주장하지 않는다.

같은 배치·기록 부하의 `d83_same_placement_disabled_rpc_diagnostic_r1`에서는 활성 요청을 코드에서 금지했는데도 비활성 ACK8.196초, 다음 getter ACK15초 초과가 재현됐다. 지연 중 SIGUSR2 스택 덤프11개는 Planning의 관측 메모리·가림 검사 등 통상 콜백 실행을 보였다. 이때 Planning의 기존 기본 상호 배제 그룹은 센서·계획·서비스를 함께 직렬화했고, 서비스가 실행 기회를 장시간 얻지 못했다. 실제 전방 위험이나 추월 실패와 별도의 운영/콜백 실행 문제로 기록한다. 이것이 모든 과거 센서 HOLD의 원인이라는 주장은 하지 않는다.

## 수정과 동시 실행 계약

새 모듈 `serialized_rpc.py`는 일반 콜백 그룹과 RPC 그룹이 하나의 상태 실행권을 공유하게 한다. RPC 담당 executor 작업자는 현재 일반 콜백이 끝날 때까지 기다린다. 대기 중인 RPC가 있으면 새 일반 콜백은 실행권을 양보한다. RPC는 현재 Planning/센서 콜백이 끝난 뒤 실행되며, 이 상태 콜백들과 겹쳐 실행되지 않는다. 이미 실행 중인 콜백을 중단하지 않고, 관측 source·수신 시각이나 안전 한도를 갱신하지 않는다. 기존 독립 D 진단 그룹은 유지한다. 두 executor 작업자가 필요하며 D 노드는 기존과 같은2개를 사용한다.

설치 시 기존 기본 그룹의 subscription/timer/client/service/guard/waitable만 옮긴다. 서비스에는 parameter getter/setter와 reset도 포함된다. 새 동작은 `planning_callback_scheduling:=serialized_priority_rpc`일 때만 선택하며, 읽기 전용 파라미터는 `d_planning_callback_scheduling`이다. D Launch 기본값은 `legacy`이고 완료 v61/A/B/C의 노드와 Launch는 변경하지 않는다. 추종·회피·속도 계산 알고리즘과 안전 검사 자체도 바꾸지 않는다. `/planning/phase_d_runtime`의 `callback_scheduling`과 `callback_admission`으로 실제 선택과 처리 수를 확인할 수 있다.

진행 중인 일반 콜백이 끝나기 전 RPC가 진입하지 않고 대기 RPC가 다음 일반 콜백보다 먼저 실행되는 검사와, 실제 ROS2 2작업자 executor의 과부하 timer/RPC 시험이 통과했다. 실제 시험은 서비스8회를 처리하면서 상태 콜백의 최대 동시 실행 수1을 확인했다. 초기 테스트의 별도 ROS context 연결 실수는 첫 실패 로그에 남기고 명시적 client executor로 수정했다. 전체 선정812검사(160.82초)와2패키지 빌드도 통과했다.

## 실제 출발 없는 비교

D84 고정 소스는 `d84_rpc_admission_runtime_r1/`, 지문은 `f1c3ae0129984f370d10a54a20cc9ed820cd54a377641e68c3e2adafb2c2d764`다. `d84-frozen-source-manifest-r1.json`, `d84-frozen-runtime-package-receipt-r1.json`, `d84-preserved-calibration-native-files-r1.json`에 소스·프로필·아카이브 SHA와19개 보정/native 파일의 기존 바이트 일치를 연결했다.

새 단일 스택에서 실제 설정·지문, actuator startup brake0.8→ready0.65, 실제 정지와 Ctrl 발행자1개,11개 D 프로세스 소켓의 own getsockopt와 같은 inode 진단16777216바이트를 확인했다. 호스트 `rmem_max=8388608`, `rmem_default=212992`이고 기본 전송 프로필은 변경하지 않았다.

동일 A301 start5/NPC25 K5/이동10km/h 배치와 같은 원본 bag·ray 기록 부하의 `d84_same_placement_disabled_rpc_diagnostic_r1`에서 RPC32개가 모두 ACK했고 최대0.21356초였다. 활성True를 보내지 않는 코드 가드를 유지했다. 의도된 진단 종료를 원본 error에 기록하고 실제 정지·비활성·원래 장면·임무 복구와 bag 정상 종료를 확인했다. `d84-disabled-rpc-load-comparison-r1.json`을 따른다. 이 결과는 실제 추월 성공이 아니다.

그 뒤 종료된 의도적 실패 진단만 원본 SHA·전량 복원 일치 검증 후 압축하고, 같은 스택에서 엄격90초 정지 수신 검사를 수행한다. 결과는 `d84-udp8m-r1-passive90.json`과 `d84_udp8m_r1_stationary_localization_diagnostic/receipt.json`을 따른다. 결과 파일이 없거나 success=False이면 통과로 표시하거나 출발하지 않는다. maxsourcegap≤0.35초, READY100%, 새HOLD0, 실제 정지·단일 제어·ACK가 모두 필요하다.

## 저장 공간과 증거

D83의 출발 없는 진단에서 기록 부하와 ACK 대기로 디스크가 소진됐다. 종료 스택의 정지 영수증 쓰기가 실패해0바이트로 남은 파일도 보존한다. `d83-r2-stop-and-owned-scene-recovery-r1.json`과 `d83-r2-ultimate-original-scene-parked-r1.json`은 별도 재확인한 소유 프로세스 종료·Ctrl0·시험NPC 제거·궁극 원래 위치·P단·브레이크0.65·실제정지 증거다. 기존 실패 summary의 복구 필드를 성공으로 고쳐 쓰지 않았다.

사용자가 승인한 종료 D 임시 수신파일과 실패 bag/ray에만 압축 교체를 적용했다. 임시79디렉터리5.44GB의 전량 검증 및 복원명령은 `d83-authorized-closed-transport-r2/index.json`, 추가 종료 실패자료는 `d83-closed-failed-only-preservation-r3.json`과 `d83-closed-failed-rays-only-preservation-r4.json`에 있다. 모든 원본 메시지와 manifest·SHA·복원 방법을 보존한다. 기존 성공D와 v61/A/B/C 자료에는 이 교체를 적용하지 않았다.

디스크가 꽉 찼을 때 자동 심사는 미확인 컨테이너에서 여러 경로를 root로 바꾸는 요청을 거절했고 그 요청은 실행되지 않았다. 호스트 Docker ID와 `/workspace` bind mount 및 도구SHA를 양쪽에서 확인한 뒤, 단일 종료 D 임시 디렉터리와 완전히 복구된 단일 D83 실패 bag으로 각각 범위를 좁힌 작업은 승인됐다. root는 예약 공간에 검증 압축본을 쓰기 위해서만 사용했다. 해당 실패 bag은 아카이브·복원명령과 원본/전량 decode SHA 검증 영수증을 저장한 뒤 비압축 표현을 교체했다. 호스트 파일시스템이나 예약 블록 설정을 변경하지 않았다.

`tools/s4_d_failed_ray_chunks.py`는 파일별 원본 SHA와 압축 해제 전량 바이트를 검증하고 영구 영수증을 fsync한 후 그 파일의 중복 표현을 교체한다. 디스크에 거대한 임시 전체 복원본을 만들 필요가 없다. 실패D·정상 종료bag·전체 D writer 종료·원본파일 열린fd 부재·manifest 일치가 필수이고 성공자료는 거부한다. `s4_closed_bag_preservation.py --closed-failed-only`도 같은 닫힌 실패 범위에서 사용하며, 압축 성공으로 장면 복구가 증명됐다고 해석하지 않는다. 보존 관련6검사와 저장감시3검사가 통과했다.

새 `tools/s4_d_storage_guard.py`는 기록 전 여유를 검사하고 한계에 이르면 자신이 시작한 관측기에만 SIGINT1회를 보내 기존 stop/restore finally를 실행시킨다. 제어 발행·센서 설정·ROS 파라미터를 변경하지 않는다. 여유 공간 검사 실패는 출발 전 실패로 기록한다. 이미 승인한 범위에서 충분한 공간을 확보한 뒤에만 실제 주행을 시작한다. 성공D 자료의 추가 압축은 별도 질문의 사용자 답변 전까지 대기한다. 검토 대상은 `d84-proposed-successful-d-preservation-scope-r1.json`이다.

## 재현 명령

현재 소유 스택이 있으면 중복 Launch하지 않는다. 변경·빌드·노드 교체는 비활성·실제정지·이전 소유자식 종료·Ctrl0 확인 순서를 따른다. 아래는 정지 상태로 D84를 선택하는 명령이며, 엄격90초/ACK/실제 설정을 검증하기 전 start하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d84_rpc_admission_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  tracking_profile_file:=/workspace/config/s4_d/tracking_adaptive_velocity.yaml \
  planning_callback_scheduling:=serialized_priority_rpc
```

D20 시험 설정은 NORMAL20、ENTRY18、HOLD/RETURN20km/h다. 실제 D84 추월의 성능을 확인한 수치로 오해하지 않는다. 같은 지문에서 동일 실패 배치부터3개 실제 추월·복귀 및 NORMAL 실측/명령≥18km/h 연속3초, 기대추종, 정적 Lane/Offset/자연복귀 실제회귀, 독립6종안전·원본CDR/ray/IMU·후방ID/복귀간격 감사를 모두 통과하고 최종 검증·보존 후에만 D 완료 커밋을 만든다. 그 뒤 E, E 완료 뒤 F를 순서대로 진행한다. Git push는 사용자가 수행한다.

엄격90초 결과는 `d84-udp8m-r1-passive90.json`의 success=True다. 852개 완성source, 최대간격0.283초, READY100%, 새HOLD0, 정지불변 위반0이며 actual socket/ACK/정지/Ctrl1과 같은 지문·프로필을 사용했다. 이것은 실제 추월·복귀의 완료 판정을 대신하지 않는다.
