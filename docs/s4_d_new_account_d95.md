# D95 새 계정 환경 복구와 실제 추월 미진입

D는 미완료이며 E/F는 시작하지 않았다. 이번에는 D94 고정 코드와 프로필을 그대로 사용했다. 실행 지문은 `430108a48169303bae72d50cbd91bd02d12759bdf94de5cee6785de160a19f89`, 프로필은 `config/s4_d/planning_native_bounds_d94.yaml`이다. 완료 v61/A/B/C, 센서, 지도, 저장 미션, 안전 기준은 변경하지 않았다.

일반 S4의 비활성·실제 정지·브레이크 반영을 확인하고 소유 Launch를 종료해 제어 발행자0을 확인했다. 이후 단일 D 스택으로 전환했다. 새 계정의 K-City·Sonata를 화면과 실제 상태로 확인했다. MORAI에서 현재 활성 센서를 별도 파일로 저장·복사한 결과 기준 스냅샷과 바이트까지 동일했다. SHA는 `d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5`다. 센서를 생성·삭제·편집하지 않았다. 현재 Wi-Fi와 D 소켓은192.168.0.51로 일치했다. 저장 경로는18개 경유지, SHA `1bbfe6973c5652dee505cdca7c139eaa452e03b5726c873f2452368f2bdd7820`을 유지했다.

| 시험 | 결과 | 판정 |
|---|---|---|
| R1 정지90초 |827쌍, 최대0.170초, READY100%, 새HOLD0|해당 구간 통과|
| R1 이후 출발 전 |정지 검사 종료80.562초 뒤 source age0.614923초 HOLD, 원시 IMU와 Localization 모두9.589초 source 공백|출발 금지, NPC 생성·재배치 없음|
| 화면 전면/후면 각90초 |두 조건 모두 새 원본 지속, IMU 최대0.095/0.099초, 결합0.153/0.133초|화면 비활성 자체를 원인으로 확정할 근거 없음|
| R2 정지90초 |845쌍, 최대0.137초, READY100%, 새HOLD0, 실제 제동 ACK,11프로세스16MiB 소켓|해당 구간 통과|
| R2 실제 A301 시작5m/NPC25m |NPC K5 10km/h, Ego 최고20.163624km/h,60초 동안 NORMAL만, 안전6종0|추월·복귀 미완료로 실패|

R1의9.589초 공백은 Localization 단독 지연이 아니다. 별도 원시 IMU 중계에서도 동일했다. 당시 원본 발행과 DDS 누락을 완전히 구분할 기록이 부족하므로 정확한 상류 원인은 미확정이다. 새 계정이나8MiB가 모든 환경 문제를 해결했다고 선언하지 않는다.

추가한 읽기 전용 `tools/s4_d_imu_dds_probe.cpp`는 Fast DDS의 writer sequence, DDS 발행·수신 시각과 IMU 원본 CDR을 기록한다. 제어·센서 변경·Planning 정답 입력이 없다. ROS 원본1765개와 CDR SHA 및 source가 일치했다. R2 연속900초 관측34940개 중 최대 source 간격0.351초의 양끝 writer sequence는140510→140511이고 DDS 전달은 각각 약0.043/0.087ms였다. 그 구간은 전달된 연속 두 DDS 표본의 원본 시각 자체가 벌어져 있었다. 이전9.589초 사건의 원인까지 소급해 확정하지 않는다.

R2의 기능 실패는 sensor HOLD 실패와 구분한다. 최초4.326초부터 `D_PREPARED_APPROACH_CONSUMED`70표본,6.960초부터 `D_PREDICTED_TRAFFIC_CONFLICT`7표본,9.121초부터 `D_FRESH_PASSING_SPACE_UNPROVEN`127표본을 확인했다. 진입 계산이 유예된 NORMAL 추종 중 소모된 준비 경로를 폐기·갱신하지 않아 최초 진입 창을 놓쳤다. 늦은 시점의 예측 충돌 여유0.177943m는 기존0.4m 미만이므로 거절 자체는 정상이다. 이후 필요한 복귀 시작112.610m는 준비 경로106.900m를 넘어 거절됐다. 안전 검사를 삭제해 통과시키지 않는다. 다음 D96은 준비 경로 갱신과 준비 여유를 별도 프로필에서 검증한다. 예측 충돌 검사의20km/h 상한과 모든 안전 한도를 유지한다.

R2 실제 시험은 종료 후 NPC 제거·원래 새 계정 장면 복원·실제 제동을 확인했다. D 소유 스택 종료 후 제어 발행자0, 실제 속도0.000048km/h, P단·브레이크0.65를 확인했다. 추월이 없던 시험의 후방 판단 표본 부재를 실제 추월 검증 성공으로 취급하지 않는다.

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d95_new_account_recovery_r1/` 및 `d95_new_account_recovery_r2/`다. 실제 시험은 R2의 `d95_native_fixed_start5_npc25_k5_pass20_r2/`에 있고, [증거 목록과 SHA](validation/s4_d_d95_checkpoint_evidence.json)가 최종 JSON·감사·원인 분석·정지 기록을 연결한다. 미해결 D 원본은 삭제하지 않았다. 이전 선정987개와2패키지 빌드는 같은 D94 지문의 결과이며, 새 알고리즘 검증 결과로 이전하지 않는다. 직접 실행 명령은 [D94 고정 실행 방법](s4_d_native_support_d94.md)을 따른다. D 완료 인증 명령이 아니다.

진단 도구 빌드 예시는 다음과 같다.

```bash
g++ -O2 -std=c++17 -I/opt/ros/humble/include/fastrtps \
  tools/s4_d_imu_dds_probe.cpp -L/opt/ros/humble/lib \
  -Wl,-rpath,/opt/ros/humble/lib -lfastrtps -lfastcdr -pthread \
  -o /tmp/s4_d_imu_dds_probe
/tmp/s4_d_imu_dds_probe 90 /tmp/d95_imu_new_observation.jsonl \
  /workspace/config/s4_d/dds_udp_only_8m.xml
```

동일 출력 파일은 덮어쓰지 않는다. 이 도구는 ROS 스택을 시작하지 않는다. D의3배치·기대 추종·정적 실주행 회귀와 최종 감사를 마치기 전 E/F로 넘어가지 않는다. push는 수행하지 않는다.
