# D 원본 수신 및 처리 지연 진단 — D79 미완료

현재 D84는 미완료이며 E/F는 미착수다. D84는 센서/계획과 RPC의 상태 직렬 실행을 유지하면서 대기 RPC에 실행 기회를 보장하는 명시적 D 모드다. 같은 배치의 출발 없는 기록 부하 진단에서32개 RPC 모두 ACK(최대0.21356초)했고 장면·임무·정지를 복구했다. 같은 고정 지문의 정지90초는852source·최대0.283초·READY100%·새HOLD0으로 통과했다. 선정812검사·2패키지 빌드, 실제11프로세스16MiB socket·actuator ACK·비활성/Ctrl1을 확인했다. 현재 지문의 유효 실제 추월 배치는0이며 동일 실패 배치 재시험이 다음 단계다. 고정센서와 완료v61/A/B/C 및 원래 안전한도는 유지한다. [D84 수정·증거·실행 명령](s4_d_rpc_admission_d84.md), [SHA 증거 색인](validation/s4_d_d84_checkpoint_evidence.json)을 따른다. 아래 이전 기록은 당시 결과로 보존한다.


현재 D83은 미완료이며 E/F는 미착수다. D83 선정 803검사·집중 152검사·2패키지 빌드는 통과했다. 동일 코드의 정지90초 R1은 최대 source 간격0.358초로 실패했고 R2는848source·최대0.285초·READY100%·새HOLD0으로 통과했다. 실제 동일배치 재시험은 서비스ACK15초 초과로 중단됐고, bag 종료 뒤 지연된 활성/비활성 적용이 관측되어 유효 주행 성공으로 세지 않는다. 원본 bag 구간 최고속도는0.000031km/h였으며 종료 뒤 순간 동작은 완전 관측됐다고 주장하지 않는다. 시험NPC 제거, 비활성ACK, 실제정지·단일제어 확인 후 소유스택을 종료(Ctrl0)하고 사용자 원래장면으로 복구했다. 현재 P단·브레이크0.65, 주행 없음이다. 기존센서·완료v61/A/B/C·안전한도는 유지한다. [D83 원인·프로필·재현](s4_d_adaptive_ego_velocity_d83.md), [D82 정확 처리 최적화](s4_d_throughput_d82.md), [원본 증거 SHA](validation/s4_d_d83_checkpoint_evidence.json)를 따른다.


현재 D81은 미완료다. 같은D80고정코드(790선정검사·2패키지빌드)와D전용UDP-only8MiB로 실제11프로세스16MiB socket·actuator ACK·정지90초(855source/최대0.347초/READY100%/HOLD0)를 통과했다. 동일실패배치의 실제주행은 NORMAL→AVOID_ENTRY·최고21.11km/h 뒤약8.16초에Planning출력신선도 실패로 중단했다. 6종안전사건0·실제정지·비활성·장면복원·실패원본보존을 확인했다. 추월·복귀는미완료다. 현재소유스택을종료하고출력갱신지연을분석하며, 완료v61/A/B/C·고정센서·안전한도를보존한다. E/F는미착수다. [D81실제결과](s4_d_udp8m_d81.md), [D80입력순서수정](s4_d_input_scheduling_d80.md)을 현재근거로 삼으며 아래는이전시점의기록이다.

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 알고리즘 지문은 `59cd08304f8626dc21ebb8498f2bacce1734e17e47a60ac59792b6c34317c380`이며 v61/A/B/C 완료 코드와 센서 설치값은 보존한다. D67은 같은 알고리즘의 명시적 DDS 수신 설정 비교다. E/F는 미착수다.

D66 `d66_fixed_start5_npc25_k5_pass20_r3`는 실제 NORMAL→ENTRY→HOLD, 최고20.4709km/h를 수행했지만 source age0.610256초에서 원래0.6초 안전 정지로 실패했다. 충돌·빈 경로·금지 B2·물리 C3·도로 포함 미증명은0이고 센서HOLD1이다. 원래 장면 복원 및 종료 bag의 완전 무손실 압축을 확인했다. 정지 시각은1795184344438256449ns다.

| 같은 정지 주변의 관측 계층 | 최대 source 간격 |
| --- | ---: |
| bag 전방 원본 |0.130초|
| bag 후방 원본 |0.233초|
| bag IMU 원본 |0.083초|
| D canonical 후방 원본 입력 |0.545초|
| 완성된 D main/roof·추적 입력 |0.545초|

`d66-source-gap-forensics-r1.json`, `d66-canonical-and-dispatched-source-gap-r1.json`에 source/수신 시각을 보존했다. bag은 D 수신기2개가 놓친 −0.394/−0.280초 후방 source를 받았고, D는 bag이 놓친 −0.717초 source를 받았다. **수신기별 DDS 원본 누락은 확인했지만 물리 센서의 동시 중단으로 해석하지 않는다.** 정상 검출 계산은 main 약60–81ms·roof 약22–30ms였다. 해당 공백 동안 coordinator는 처리 중 작업 없이 새 쌍을 기다렸다. Planning 안전 한도와 source clock을 늘리거나 바꾸지 않는다.

공유 network namespace의 누적 UDP RcvbufErrors1,320,954도 확인했다. 이것만으로 해당 프레임의 커널 손실을 확정할 수는 없다. D67 정지 점검의 소켓별 drop 카운터는 시작/끝 사이 증가하지 않았으므로, 소켓 큐 외 DDS 재조립/발행 계층도 후보로 남긴다.

Fast DDS2.6.12의 [participant 수신 소켓 설정](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/xml_configuration/domainparticipant.html)을 사용한 별도 비교 프로필을 준비했다. 기본 transport/QoS/센서 토픽과 주기/수신 clock은 유지한다. 기본 Launch의 동작은 바꾸지 않으며 프로세스 환경에서 명시할 때만 적용한다.

- `config/s4_d/dds_receive_208k.xml`, SHA256 `486232d1f81ffee54d005a28e3adcd1e1882d4708a26843a10da1f405d5193df`: 명시적 요청212,992바이트. Linux 실제 수신 소켓425,984바이트를 own getsockopt 및 NETLINK_SOCK_DIAG로 확인했다. 기본 수신 소켓은212,992바이트였다.
- D67 정지30초 점검은252개 완성 source·READY100%였지만 최대 간격0.547초여서 비교 자격 기준0.35초를 넘었다. **실주행 재개하지 않았다.** `d67-buffered-passive-r1.json`과 소켓 용량·누락 계수 before/after를 따른다.
- `config/s4_d/dds_receive_8m.xml`: 추가 비교용이며 아직 적용/검증하지 않았다. `tools/s4_d_trial.py`는 해당 XML의 요청값에 대응하는 실제 Linux 수신 용량을 소유 D 프로세스 소켓에서 확인하고, 제한에 걸린 용량으로는 출발하지 않는다.

호스트의 `net.core.rmem_max`와 `rmem_default`는212,992바이트다. 컨테이너의 sysctl은 읽기 전용이었고, 호스트의 `sudo -n sysctl -w net.core.rmem_max=8388608`은 `sudo: a password is required`로 실패했다. 커널 값은 변경되지 않았다. `host-d67-receive-ceiling-receipt-r1.json`에 변경 전후 값과 고정 센서 SHA256 `d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5`의 일치를 보존했다.

8MiB 비교를 위한 호스트 명령은 다음과 같다. 이는 최대 허용치만 바꾸며 기본값은 바꾸지 않는다. 사용자의 실행 완료 후 최대값과 실제 소켓 용량을 확인하고 정지 비교부터 다시 수행한다. 아직 이 설정을 최종 검증 프로필로 표시하지 않는다.

```bash
sudo sysctl -w net.core.rmem_max=8388608
```

프로필 선택 형식은 다음과 같다. 아래8MiB 비교는 위 상한과 정지 비교를 확인하기 전에는 주행용으로 사용하지 않는다. 기본값은 주행 비활성이다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_receive_8m.xml \
  ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml
```

기존 D61 첫 완결 추월·복귀 증거는 해당 지문의 역사적 성공으로 유지한다. 현재 지문의 반복3배치, 명시적 기대 추종, 정적 Lane/Offset/자연 복귀 실제 회귀, 최종 회귀·보존·D 완료 커밋 전에는 D 완료 및 E/F 착수를 선언하지 않는다.

## D68 권한 없는 대안 비교

8MiB 호스트 인증 응답을 기다리는 동안 `config/s4_d/dds_udp_only_208k.xml`로 D 프로세스의 builtin 공유메모리 경로를 제외하는 별도 UDPv4 비교를 준비했다. 이는 명시적 D 프로세스 환경에만 적용하며 MORAI 센서 설정은 바꾸지 않는다. 실제0.8→0.65 브레이크 ACK·READY·Ctrl1을 확인하고 정지30초 비교 중이다. 결과 전에는 성공이나 최종 프로필로 표시하지 않는다.

현재 알고리즘/도구의 선정737개 회귀검사(224.75초)와99개 D 검사·2패키지 빌드는 통과했다. 실제 최종 반복과 정적 회귀를 대신하지 않는다. `d67-selected-regression-r1.xml/.log`를 따른다.

D68 UDP-only 정지 비교는 **통과**했다. 완성 source270개·최대 간격0.237초·READY100%·새 sensorHOLD0이며 실제 차량 정지/브레이크/주행 비활성/Ctrl1을 확인했다. 동일 알고리즘·명시적 UDP-only 프로필로 첫 초기 간격20m 실제 캠페인을 시작했다. 이 정지 성공을 추월 성공으로 세지 않는다. 호스트 상한은212,992 그대로이며 앞선 sudo 설정 요청은 현재 프로필 진행에 필요하지 않아 철회했다. 8MiB XML은 미실행 비교용으로 보존한다. UDP-only 실제 소켓 용량은425,984바이트이며 프로필 SHA와 각 소유 D 프로세스 소켓을 trial before/after에 기록한다.


## D77–D78 원본·처리 순서·권한 상태

D77 `d77_fixed_start5_npc25_k5_pass20_r2`는 최고18.9491km/h·NORMAL만 수행하고3.452초에 `SENSOR_SOURCE_STALE` 정지했다. 마지막 사용 source 나이0.617565546초다. 원본6종 중 센서HOLD1이며 나머지5종은0이다. 원래 장면·비활성·정지 복원을 확인했고 bag·ray/CDR은 full round-trip과 SHA를 검증해 무손실 보존했다.

원본 window `d78-original-d77-pipeline-stop-window-r1.json`에서 roof832 epoch는 canonical에 도착했지만 이전 rear821 ROI 완료가 늦어 단일 in-flight 전달을 기다리는 동안0.15초 admission을 넘겼다. 다음843/854 roof epoch는 bag 수신자에는 있고 primary+fallback에서는 없어, 모든 수신기나 센서 자체의 중단으로 단정하지 않는다.

D78 `rear_cloud_coordinator.py`만 최대2개 원본 epoch를 동시에 처리한다. tracker가 받는 것은 여전히 세 원본의 완결·정확한 source 묶음이다.20ms pairing·0.15초 dispatch admission·0.35초 worker timeout·최종0.5/0.6초 안전 clocks는 유지한다. 집중135검사·2패키지 빌드를 통과했고, 설치 경로에서 실제 알고리즘 지문은 `505071200960667566df83c0c833ff5bd1032a0b58d4c97bf6c91e2bb64de839`다.

| 정지90초 비교 | 고유 source | 최대 간격 | READY | 새 HOLD | 판정 |
| --- | ---: | ---: | ---: | ---: | --- |
| D77 hybrid primary/fallback |774|0.338초|100%|0|통과 후 실제D77 실패|
| D78 R3 같은 전송 |758|0.446초|100%|0|운영 기준 실패·출발 안 함|
| D78 R4 MORAI 포커스만 변경 |750|0.425초|100%|0|운영 기준 실패·출발 안 함|

R3 입력 나이 p50/p95/max는0.113881/0.224795/0.466937초다. 포커스 변경 뒤 화면 FPS4.2→40을 관측했지만 source 공백이 남아 해결로 판정하지 않는다. 그래픽 품질HIGH·센서·장면 설정은 바꾸지 않았다. 근거는 `d78-diverse-passive-r3.json`, `d78-diverse-passive-r4.json`, `d78-morai-focus-fps-observation-r1.json`이다.

호스트 읽기 전용 `sudo -n true`는 비밀번호 필요로 실패했고 rmem_max는212992다. `host-d78-readonly-sudo-availability-r1.json`을 보존했다. 이전 AppArmor 해제 컨테이너 sysctl 재시도는 자동 승인 심사가 보안 경계 확대를 이유로 거부했으며 실행·우회하지 않았다 (`d75-automatic-approval-review-rejection-r1.json`). 비밀번호를 수집하지 않는다.

사용자가 Ubuntu 호스트에서 `sudo sysctl -w net.core.rmem_max=8388608`을 실행한 뒤, 실제 kernel 값·센서 snapshot 일치·D 전용8MiB 프로필의 실제 수신 socket 용량을 검증한다. 현재 소켓이 자동 확대됐다고 가정하지 않는다. 비활성·정지·소유 노드 종료 후 프로필을 명시해 새 노드를 기동하고, 실제 actuator ACK와 정지 검사를 통과해야만 실제 실패 배치 재시험을 진행한다. `dds_receive_8m.xml`은 준비된 비교 프로필이며 검증 성공 프로필은 아니다.


## 현재 D78의 정확한 재현 명령 — 주행 비활성 중간 버전

기존 스택이 실행 중이면 중복 실행하지 않는다. 소유 노드 정지·제어 발행자0개를 확인한 새 기동에만 사용한다. 아래는 완료된 D 주행 프로필이라는 뜻이 아니다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_shm64m_udp208k.xml \
EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_208k.xml \
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_208k.xml
```

호스트 상한 변경 확인 후의8MiB **비교 준비 명령**은 다음과 같다. 현재 미적용·미검증이며, 실제16MiB Linux socket·정지 수신·actuator ACK를 확인하기 전 출발하지 않는다.

```bash
ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_receive_8m.xml \
EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_receive_8m.xml \
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_receive_8m.xml
```

동일 실패 배치 재시험의 실행 인수는 `d78-host-buffer-comparison-preparation-r1.json`과 기존 `d78-feasible-gap-campaign-plan-r4.json`에 보존했다. 전송 프로필 최종 선택 후 새 결과 디렉터리를 사용하며 과거 실패 결과를 덮어쓰지 않는다. 전체 D 완료에는 서로 다른3배치의 실제 추월·복귀·18km/h 이상 NORMAL3초,6종 독립 안전 감사·rear ID·원본 센서 감사,차단 차선 추종·정적 Lane/Offset/자연 복귀 및 최종 회귀가 계속 필요하다.


## 2026-11-21 D78 실제8MiB 적용 및90초 비교

기준 체크포인트는 `717ac766b1ad27b8b73c601aded91061fbb42c19`, D알고리즘 지문은 `505071200960667566df83c0c833ff5bd1032a0b58d4c97bf6c91e2bb64de839`다. 기본 전송 프로필·센서 설치·프레임 변환·안전clock은 변경하지 않았다.

D구성의 실제 수신 socket은 `tools/s4_socket_getsockopt_audit.c`로 성공한bind직후 같은 descriptor에getsockopt를 호출해 기록했다. 주소·옵션·메시지·반환값을 바꾸지 않는다. 두 native감사 검사에서 실제 socket값·NETLINK값 일치 및 bind 오류보존을 확인했다. `tools/s4_d_getsockopt_verification.py`는 각실제D PID의 감사라이브러리 로드와 현재 살아있는동일inode를 대조한다. 실제D11개 모두16777216바이트로 일치했다. 이증명은 별도probe만으로 대체하지 않는다. 근거는 `d78-8m-r1-actual-getters-and-diagnostics.json`, 라이브러리와PID별원본은 `d78_8m_socket_audit_r1/`다.

| 비교 | 코드 | 고유source | 최대간격 | READY | 새HOLD | 결과 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| D77 SHM64/UDP208 |02ea|774|0.338초|100%|0|정지통과 후 실제실패|
| D78 R3 SHM64/UDP208 |5050|758|0.446초|100%|0|간격기준실패|
| D78 R4 같은설정/foreground |5050|750|0.425초|100%|0|간격기준실패|
| D78 8MiB R1 |5050|826|0.325초|100%|1|LOCALIZATION_UNAVAILABLE 실패|
| D78 8MiB R2 +진단기록 |5050|802|0.329초|100%|0|정지90초 통과|

R1의 READY 표본100%만으로 HOLD를 누락시키지 않는다. status에 남은고유 last_hold_event1건을 검사해 실패했다. R2는 기록한 세Perception원본 frame에도 fault가 없었다. R1의 위치정합 실패 원인은 미확정이며 R2통과를 원인수정 증명으로 해석하지 않는다. 실제전송 프로필·기록부하 차이도 남겨 상한변경 하나의 인과효과로 단정하지 않는다. 원본 결과는 `d78-8m-r1-passive90.json`, `d78-8m-r2-passive90.json`; 진단원본은 `d78_8m_r2_stationary_localization_diagnostic/bag`다.

디스크 여유269MiB에서 원본 일괄교체는 자동승인심사가 거부해 실행되지 않았다. 사용자가 이후 종료된D실패자료의 무손실압축표현교체를 명시적으로 허용했다. `d78-8m-storage-authorization-r1.json`과 `d78-8m-authorized-failed-storage-r2.json`에 범위·복원영수증을 보존했고, 복원근거없는D60/D62는 제외했다. 성공D및v61/A/B/C증거는 유지한다. 설치파일47417개와 대조한 재다운로드가능VSIX캐시4개의 정리영수증도 별도로 보존했다. 이는 실험원본 제거와 분리된 캐시정리다. 약6GiB를 확보한뒤 새스택을 기동했다.

현재 실제시험은 `run-d78-8m-actual-campaign-r2.py`, 배치는 `d78-8m-actual-campaign-plan-r1.json`, 진행은 `d78-8m-actual-campaign-progress-r1.json`이다. 같은실패배치 후 두seed배치를 순차실행하며 하나라도실주행·6종안전·원본감사·추적/후방ID/보존 검사가 실패하면 캠페인을 중단한다. 이단계는 D완료가 아니다.
