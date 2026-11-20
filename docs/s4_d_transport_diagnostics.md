# D66–D68 원본 수신 공백 진단 — D 미완료

현재는 호스트 권한이 필요 없는 `dds_udp_only_208k.xml` 정지 점검을 통과하고 같은 프로필의 실제 반복을 진행 중이다. D는 미완료다. 아래8MiB 설정 요청은 과거 비교 준비 기록이며 현재 진행에는 필요하지 않다.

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
