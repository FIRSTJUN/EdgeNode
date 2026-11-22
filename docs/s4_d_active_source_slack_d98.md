# D98 활동 중 계산 시작 여유 강화

D97의 고정 첫 배치는 실제 추월·복귀·NORMAL3초·독립 감사를 통과했으나, seed2026112066의 시작5.960m/NPC26.394m 배치는 복귀 중 source age0.600275초로 실패했다. D는 미완료이며 E/F는 시작하지 않았다. [D97 실제 결과와 원본 근거](s4_d_ground_neighbors_d97.md)를 보존한다.

실패 입력의 원본 시각은1795356147606000000ns, HOLD는1795356148206274981ns다. guard 수신 후 경과0.371465372초와 source age0.600274981초로부터, 최초 수신 때도 source age는0.228809609초였다. 원래0.6초 한도까지 남은 여유는 최대0.371190391초였다. 해당 복귀 계산은 보존 관측 검사174.04ms·PP검사73.56ms·전체301.70ms를 기록했다. 입력 처리와 후속 검사 여유까지 부족해 만료됐다. 원시 IMU/Localization/Ego의 최대 source 간격은0.077/0.077/0.080초였으며 별도의 원시9.589초 중단과 구분한다.

D98은 기존 계산 결과와 source 시각을 유지하고, 활동 중 계산을 **시작하기 위한 최소 여유**만 별도 프로필에서0.40초로 강화한다. `phase_d_active_minimum_source_slack_sec` 기본값0은 기존 추정 예산 동작을 유지한다. 설정한 경우 최근 측정 예산과 설정값 중 큰 값을 요구한다. NORMAL·추종·진입 준비 예산은 유지한다. 여유가 부족하면 기존 경로·센서 시각을 갱신하거나 새 주행 허가를 발행하지 않고 다음 원본 입력을 기다린다. 실제 fault·만료·기존 HOLD는 기다리지 않고 기존 정지 처리로 진행한다.

원래0.5/0.6초 source·Control 유효성, 최종 시각 검사, 모든 기하·차체·충돌·경계·조향·횡가속도·후방·복귀 검사는 유지한다. D97 원본 포인트 계산 최적화와 D96 준비 경로 갱신도 유지한다. v61/A/B/C 완료 소스·프로필·기존 기본 S4 Launch·사용자 고정 센서는 변경하지 않았다. 단순히 결과 끝의 시각을 새 것으로 바꾸지 않는다.

실제 실패 수신 시각을 사용한 검사에서 기존0.265초 추정은 계산을 시작하지만 새0.40초 기준은 유예함을 확인했다. 새 완성 source의 여유0.46초에서는 계산을 허용하고, 실제 source fault는 즉시 기존 정지 경로로 보낸다. 관련44개 검사와 두 패키지 빌드1.37초가 통과했다. 센서·보정·기존 native19파일 SHA를 유지했다. 선정 전체 회귀·정지90초·실제3배치는 새 지문으로 검증한다. 이전 배치 성공을 새 버전 완료로 이전하지 않는다.

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d98_active_slack_r1/`, 고정 실행 지문은 `0ef911826e0eaa370a4dcfa208ba353ba44fa1808b737d81469436c4e0ba8828`이다. `frozen-runtime-receipt.json`이 고정 소스·세 native 바이너리·Launch·프로필·빌드 설정과 묶음 SHA·복원 명령을 연결한다. 기존 D97 원본 비교18시각의 검출 계산 소스·바이너리는 변경하지 않았다.

기존 스택의 비활성·실제 정지·소유 종료와 제어 발행자0을 확인한 뒤 다음 개발 실험 명령을 사용한다. 완료 인증 명령이 아니다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d98_active_slack_r1/runtime:$PYTHONPATH
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_active_slack_d98.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2 \
  native_support_bounds:=true \
  native_ground_neighbors:=true
```

실제 파라미터·고정 코드 적재·현재 IP·16MiB 수신 소켓·브레이크 ACK·제어1개를 확인하고 정지90초 최대0.35초/READY100%/새HOLD0을 통과해야 출발한다. 반복3배치·기대 추종·정적 실주행 회귀와 최종 감사까지 통과하기 전 D 완료 커밋을 만들지 않는다. 미해결 D 원본은 보호하며 D 완료 후 사용 완료 대용량 정리와 E→F→통합을 진행한다. push는 수행하지 않는다.

선정1029개 회귀175.04초가 모두 통과했다. 단일 비활성 D 스택의 실제 파라미터0.40초,11프로세스 수신 소켓16MiB, 실제 브레이크 ACK·제어 발행자1개와 고정 코드·바이너리 적재를 확인했다. 정지90초와 실제 재시험은 아직 개별 결과로 판정한다. [현재 증거 SHA](validation/s4_d_d98_checkpoint_evidence.json)를 따른다.

## 실제 결과 — 프로필 실패

정지90초는836쌍·최대0.187초·READY100%·새HOLD0으로 통과했다. 그러나 동일 고정 배치의 실제 시험은 NORMAL→AVOID_ENTRY→AVOID_HOLD 뒤 약17.4초에 `live topic freshness failed after latest DDS admission`으로 실패했다. 최신 샘플에서 sensor READY·matched age0.195084초, 제어 메시지 수신 age0.029498초였지만 목표속도0.650205초·FSM0.650082초로 갱신 기준0.6초를 넘었다. 독립6종 안전 사건은0이지만 추월·복귀 성공이 아니며0.40초 프로필을 최종 선택하지 않는다. 감독자 정지·장면 복원·실제 P단·제동과 D 소유 종료·제어0을 확인했다.

0.40초 시작 여유만으로는 계산과 출력 주기를 함께 충족하지 못했다. 목표속도나 경로의 시각을 재발행해 숨기지 않는다. 종료된 원본을 기반으로 정상 복귀 경로의 구성요소를 측정했으며, 약68ms 중59ms가 장애물 메모리 갱신이었다. 초기 빈 경로로 측정한 거절 비용은 성능 근거에서 제외한다. 이 오프라인 측정은 Domain119의 무회전 Planning 노드·제어0에서 수행했고 실제 callback 완전 재현이나 새 주행 성공으로 주장하지 않는다.

선정1029개는 판정0실패·0오류였지만 판정 후 idle 작업자의 종료를 기다렸다. 소유 검사 작업자와 부모에 SIGINT를 보내 종료 대기를 정리한 뒤 실제 검사 프로세스 exit0도 확인했다. 이 종료 처리는 실제 D 스택이나 센서를 변경하지 않았다. 종료 영수증과 실패 요약·감사·비용 기록을 현재 증거에 추가했다. D 미완료, E/F 미착수다.
