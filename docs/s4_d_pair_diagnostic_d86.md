# D86 삼중 source 결합 예외 관측 — D 미완료

최신 실제 이동 계측에서 상세 예외를 포착했다. 원인은 `ancillary_surfaces.py`의 내부 tuple/list 연결 오류이며 JSON replay로만 검사해 놓친 D 전용 코드 문제다. [D87 수정·실제 재검증](s4_d_tuple_source_fix_d87.md)으로 이어진다. 아래 미확정 원인 문장은 당시 진단 범위로 보존하며, 현재 원인을 센서 설치나 버퍼 적용 실패로 확대하지 않는다.

현재 보존 기준은 D85 reset 경계 수정 WIP `1201af84de8909e336882af78d185279d28dc5db`다. 완료 v61/A/B/C 소스·설정과 사용자 고정5센서, source0.5/0.6초 및 충돌/차체/경계/조향/횡가속도/복귀 간격을 유지한다. 새 후방 LiDAR 위치는x0.431,y0,z1.078m 그대로다. 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`이며 D 완료가 아니고 E/F는 시작하지 않았다.

## 확인된 실제 실패

D85 R2 고정 지문 `c37bdbed9b26a1c39dbbd20670563e1a0f0521b9e8018c1b21fe7a73c899bc94`의857개 회귀와2패키지 빌드가 통과했다. null source 수정은 보존 R1에서 오류를 재현하고 R2에서 invalid/null6개를 검사했다. 기존 Planning Mock fixture61개는 D85를 로드하지 않은 환경에서도 `config` 부재와 dict 대신Mock 반환으로 재현됐으며 D 회귀로 섞지 않는다.

| 시험 | 정지90초 | 실제 동일 A301 start5/NPC25/K5/선행10·Ego20 결과 |
| --- | --- | --- |
| R2, native 압축 기록 | 848source, 최대0.291초, READY100%, 새HOLD0 | 최고20.013580km/h, 새source HOLD1, 진입/추월/복귀0, 실패 |
| R3, 기존 비압축 기록 | 847source, 최대0.309초, READY100%, 새HOLD0 | 최고21.186688km/h,13.205836초 새source HOLD1, 진입/추월/복귀0, 실패 |

두 실제 시험은 정지·비활성·원래 장면/임무 복원·bag 종료0을 확인했다. R2 native11청크/9,957메시지는 SQLite 전체 바이트 검증을 통과했다. R3 비압축 bag도 독립 감사를 수행했다. 실제 충돌·금지 경계·물리C3·도로 포함 미입증·불필요한 empty path는0이지만 새HOLD가 있으므로6종0 및 D 완료로 판정하지 않는다. 추월하지 않아 rear-ID/실제 복귀 간격 성공도 주장하지 않는다. 신규 원본은 아직 미해결 분석용으로 보존한다.

R3 원본 분석(`d85-original-source-layer-forensics-r3.json`)에서 raw main 최대0.156초/roof0.157초, 각 Perception0.156–0.157초, tracking health0.223초와 달리 완성 atomic frame/Planning source 최대 간격은0.683초였다. health는 `D_FIXED_SENSOR_PAIR_INVALID`를 발행했다. 기존 D tracker가 frame 처리·추적 publication 안의 ValueError/TypeError/KeyError를 그 이유 하나로 묶어 상세를 잃는 지점이 있다. 오류 종류/메시지/traceback을 확인하기 전에는 물리 센서 단절·DDS 버퍼·압축·특정 알고리즘 하나로 확정하지 않는다. R2 실제11프로세스 소켓16MiB와 같은 inode 진단의 drop0은 확인했지만 모든 네트워크 문제 부재를 증명한 것으로 확대하지 않는다.

기존 HOLD의 `producer_age_sec`는 matched frame의 producer 수신 시각부터의 경과 시간이며 `status_callback_delay_sec`는 검사 시각부터 status publication 시각까지의 나이다. 순수 callback 실행 비용이나 queue 대기와 같다고 해석하지 않는다. 실제 원본 source/publication/수신 시각을 별도로 비교했다.

## 관측 전용 변경과 분리

`tracking_pair_diagnostic_d86.yaml`만 읽기 전용 `d_pair_fault_diagnostics=true`를 선택한다. 실패 이유·정지 처리는 그대로 두고 예외 종류·메시지·traceback·실제 incoming status와 원래 source를 보존한다. 로그는초당1회 이하로 제한하고 health/tracks metadata에 마지막 예외를 연결한다. 이 계측이 sensor READY나 경로 실행을 허가하지 않는다.104개 집중 계약, 고정 복사본의 선정875개 회귀(160.29초)와2패키지 빌드가 통과했다. 기존19개 센서/native 파일은 같은 SHA다.

고정 진단 코드 지문은 `8ccc5e4ed9b0b5d2ec604ae6814b28ec235276c390011b36b65fd1f5194d46a1`, 실행 복사본은 `d86_pair_diagnostic_runtime_r1/`, SHA/아카이브/복원 방법은 `d86-frozen-runtime-package-receipt-r1.json`이다. 모든 주행 비활성·실제 ACK·11프로세스16MiB 확인 뒤 같은 배치를 구성했고, 출발True 요청은 전송 전에 차단했다.582개 정지 관측/약35초에서 상세 예외는 재현되지 않았다. 의도된 종료 error를 원본 summary에 남겼고 장면 복구·정지·bag 종료0을 확인했다. `d86-pair-r1-never-arm-guard.json`, `d86_same_placement_disabled_pair_diagnostic_r1/summary.json`을 따른다. 이것은 실제 추월 검증이 아니다. 실제 이동 조건의 계측 전에는 최종 회귀 및 새 엄격90초를 통과해야 한다.

별도 `snapshot_wire.py`와 `planning_reported_wire_d86.yaml`/`tracking_reported_wire_d86.yaml`은 선택하지 않은 전송 초안이다. 원본JSON의 모든 바이트·source·공분산을 그대로 복원하며 decoded262144바이트 한도를 유지한다. 실제 D85 원본119프레임의5,799,779바이트가2,263,635바이트의 wire로 roundtrip 일치했고 최대 encode1.512ms/decode0.343ms였다. 이것은 원인 해결이나 실제 주행 성공 증거가 아니다. 현재 진단은 기존JSON 전송이며 wire 초안을 적용하지 않는다.

## 진단용 정지 기동

중복 Launch하지 않는다. 수정/빌드는 실제 정지·비활성 확인과 소유 스택 종료 뒤 수행한다. 아래는 관측용 정지 기동이며 그 자체로 출발 허가가 아니다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d86_pair_diagnostic_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_reported_time_d85.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_pair_diagnostic_d86.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

완료 v61/A/B/C의 사용 완료 bag은 새 사용자 정책으로 실제 삭제했다. 코드·지도·설정·최종 JSON/안전·성능/테스트·실행 자원은 유지하며 원본 재생 불가를 해당 보고서에 표시했다. D 완료 뒤 사용이 끝난 D 원본도 삭제한다. D 완료 후에만 E, E 완료 후 F와 통합을 진행하고 push는 사용자가 한다.

실제 이동 계측을 위해 같은 고정 복사본을 다시 비활성 기동하고 ACK·11프로세스의 실제16MiB 소켓과 새 정지90초 통과를 확인했다. 원본은 `d86-pair-r2-passive90.json`이며 source0.35초·READY100%·새HOLD0 조건을 유지한다. 최종 실제 이동의 판정은 이후 결과로 구분하고, 현재 이 체크포인트는 D 완료가 아니다.
