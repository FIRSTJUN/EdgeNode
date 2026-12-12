# D88 같은 시각의 관측 연관 수정 — 실제 재검증 실패, D 미완료

## 실제 재검증 결과

보존 체크포인트 `33fa3dfde1a4d478b26dcee5a798591767e14f06`의 같은 고정 지문으로11프로세스 소켓16MiB와 브레이크 ACK를 확인했다. 정지90초는854source·최대0.292초·READY100%·새HOLD0건으로 통과했다. A301 start5/NPC25·K5 선행10/Ego20km/h의 같은 실패 배치에서 최고20.861544km/h, NORMAL→AVOID_ENTRY→BLOCKED였다. 약5.49초에 진입했지만 약8.15초 `D_LIVE_D_PREDICTED_TRAFFIC_CONFLICT`로 정지해 추월·복귀는 완료하지 못했다.

사후 관측55/55는 하나의 ID로 연결됐고 중복 ID 시각은0개였다. 전체 관측 위치 오차 중앙값0.098306m/p95 0.369544m/최대0.459486m였다. 후방 전환 이전에 중단돼 후방 추적 정확도 통과를 주장하지 않는다. 주행 중 충돌·금지 경계·물리 경계·도로 미증명·새sensor HOLD는0건이었지만 예상하지 않은 Local Path 소실1건이 있어6종0건은 실패다. 추월 성공이 아니며 다음 반복 배치를 시작하지 않았다. 비활성·실제정지·원래 장면 복구와 소유 스택 종료/Ctrl0을 확인했다.

최종 예측은2초 미래에서 차량1과0.362240m의 여유로 기존0.4m 기준을 통과하지 못했다. 평행 공간의 추가0.7m 검사와 진입 시 최신2.3초 예측은 통과했지만, 직선 준비8m 뒤 긴 차선 변경이 시작되면서 이후 시점의 예측이 실패했다. 실제 차량 충돌이나 센서 HOLD로 이 정지를 분류하지 않는다. D89에서 안전 검사를 유지한 채 직선 준비 구간을 명시적6m로 선택하는 가설을 시험한다.

실제 자료는 `d88_association_fixed_start5_npc25_k5_pass20_r1/`, 정지 수신은 `d88-association-r1-passive90.json`, 최종 소유 종료는 `d88-owned-stop-after-actual-r1.json`이다. 결과 폴더의 `strict-safety-d88-association-first-r1.json`, `whole-view-identity-audit-d88-association-first-r1.json`과 raw CDR/IMU/광선 감사에 연결한다. 미해결 원본은 유지한다. 아래 실제 검증 전 설명은 당시 구현 기록이다.

현재 기준은 D87 보존 커밋 `2a8248e1c0508d4791be42b947a082929ef33209`다. D87 실제 시험은 tuple/list 오류0건이지만 차량 중복 ID와 별도의 늦은 source HOLD로 실패했다. E/F는 미착수다.

## 원인과 수정

동일 차량의 표면이 예측 차체 연관 경계2.765m를 약9mm 벗어나면서 새 ID가 생겼다. 실제 원본115관측의 재처리에서 최대3개 ID를 재현했다. ID2는 같은 차량의 겹치는 후면 관측이고 ID3은 약0.5m의 작은 차체 조각이었다. 갱신이 끊긴 ID의 불확실한 차체가 전방 기억에 남아 NORMAL을 정지시켰다. 단순 시간 만료로 장애물을 지우지 않는다.

새 D 전용 `source_association.py`는 같은 source의 표면이 절반 이상 겹치고 중심 차이0.75m 이하이며 기존 한 차량 크기 검사에 통과할 때만 한 관측으로 다시 계산한다. 서로 다른 기존 소유자가 있는 경우, 옆 차선·앞뒤의 별도 차량 또는 여러 후보가 있는 경우 합치지 않는다. 기존 KF 연결 후 실제 갱신된 성숙한 이동 차량 하나의 차체 안에 확장0m로 완전히 들어가는 양축0.75m 이하 조각은 새 차량 위치 측정으로 사용하지 않고 원본 표면 소유권만 연결한다. 부모의 위치·속도·공분산·이동 이력은 이 소유권 처리로 변경하지 않는다.

원본 충돌 점과 모든 차체 조각을 그대로 유지한다. 정적 확인 기억, KF 통계 경계, 센서0.5/0.6초, 실행 프로필의 pose 보간0.25초, 차체·충돌·경계·조향·횡가속도·복귀8m·평행 여유0.7m 기준을 유지한다. v61/A/B/C 완료 소스·프로필과 기존 D 기본 프로필은 변경하지 않는다. 기본값은 꺼짐이며 새 `config/s4_d/tracking_source_association_d88.yaml`에서만 선택한다.

오프라인115관측의 최대 ID는3→1이었다. 실제 MORAI 추월 성공이나 늦은 source HOLD 해결을 뜻하지 않는다. 새 계약12개 통과, 2패키지 빌드1.25초, 고정19개 보정/native SHA 보존을 확인했다. 고정 실행본의 선정892개 회귀는164.83초에 통과했다. 실제 소켓·ACK·정지90초·동일 배치 재검증 결과는 실행 후 추가한다. [검증 파일 SHA 색인](validation/s4_d_d88_checkpoint_evidence.json)에 연결했다.

## 재현과 보존

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 수정 전후 원본 재처리 결과는 `d88-original-association-replay-before-r1.json`, `d88-source-association-replay-after-r1.json`이다. 고정 실행본은 `d88_source_association_runtime_r1/`, 지문은 `04886d53a22d325685f6042ad8fbc57fa7b2582303487eec196bb6fe411c1e02`다. 코드·프로필 묶음과 복원 명령은 `d88-frozen-runtime-package-receipt-r1.json`에 있다. 중복 스택을 실행하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d88_source_association_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_reported_time_d85.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

실제3배치 추월·복귀, 기대 추종, 정적 Lane/Offset/자연 복귀, 최종 회귀·독립 안전 감사가 모두 통과하기 전에는 D 완료 커밋을 만들지 않는다. 이후 D→E→F→통합 순서를 따른다. 사용 완료 원본 삭제 정책과 [재생 불가 고지](s4_experiment_data_retirement.md)를 유지하며 미해결 D 원본은 보호한다. Git push는 사용자만 수행한다.
