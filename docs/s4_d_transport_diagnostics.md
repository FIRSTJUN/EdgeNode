# D 원본 수신 및 처리 지연 진단 — D78 미완료

현재 D78은 **호스트 수신 상한 변경 확인 대기·실주행 미착수**다. 마지막 실제 D77은 출발3.45초에 원래0.6초 source 안전 한도로 정지했다. D78은 최대2개 원본 epoch 처리로 순서 지연을 보완했으나 정지90초 두 시험의 최대 source 간격0.446/0.425초가 사전 운영 기준0.35초를 넘었다. 두 시험은 READY100%·새HOLD0이지만 통과로 재분류하지 않았고 자동 주행은 시작되지 않았다. 일반 호스트 sudo는 비밀번호가 필요하며, 사용자에게 최대값만8MiB로 바꾸는 명령 실행을 요청했다. 센서·기본 수신값·안전 한도는 유지한다. 아래 D66–D68 항목은 당시 기록이다.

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
