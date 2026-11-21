# D90 NORMAL 발행 시점과 경로 후보 분리 — 실제 검증 전, D 미완료

D89의 실제 실패를 [D89 결과](s4_d_early_entry_d89.md)에 추가했다. D는 아직 미완료이며 E/F는 미착수다. 작업은 `s4-finish`에서 이어가고 기존 완료 v61/A/B/C·고정센서·지도·경로를 유지한다.

## NORMAL 입력과 출력 처리

새 `phase_d_cancel_expired_normal_for_queued_source`의 기본값은 꺼짐이다. 새 D90 프로필에서만 켠다. `queued_source.py`는 NORMAL 계산이 끝나기 전에 source/status가 만료됐고, 실제 DDS 큐에서 같은 센서 세션의 연속된 새 원본을 가져올 수 있을 때 기존 계산을 취소한다. 새 source 간격은0.35초 이하, 현재 age와 원래 생산/발행 시각의 age는0.5초 이하이고 추적 source와 지문도 같아야 한다. 원본 guard를 우회하지 않는다. 계산을 폐기한 뒤 실제 새 메시지를 원래 callback과 sensor/distance 검사에 전달하고 다음 전체 검증을 기다린다.

새 원본의 freshness를 이미 계산한 경로에 빌려주지 않는다. 이를 위해 해당 NORMAL 계산의 비어 있지 않은 경로는 원래 최종 속도/FSM 검사까지 보류한다. 양의 속도가 나가기 직전 다시 검사하고 같은 원본 header·geometry를 전달한다. 취소된 경로·양의 속도는 내보내지 않는다. 빈 정지 경로와0속도는 즉시 전달한다. 주행 비활성 상태에서도 정상 검증한 Local Path는 표시되며0속도가 먼저 나간다. 이미 실행 중인 회피의 발행 순서는 유지한다.

새 입력이 없거나 실제 source 간격·신선도·세션·추적 조건이 맞지 않으면 기존 정지 판단을 유지한다. 가져온 오류·불연속 메시지도 버리지 않고 원래 callback에 전달한다. 실제 센서 중단, 유효하지 않은 입력, 이미 실행 중인 회피의 만료 또는 이미 발행한 경로의 만료를 새 입력으로 덮지 않는다. 원본 source/receipt/producer/status/steady 시각과0.5/0.6초 한도는 변경하지 않는다.

D90 R1은 발행된 경로 뒤에서 만료되는 원본 순서까지 처리하지 못하는 초안으로 실제 사용하지 않았다. 선정 검사에서도 기존 취소 adapter가 새 선택 필드가 없는 객체를 처리하지 못하는 회귀1건이 발생했다(923통과/1실패). 코드에서 선택 필드 기본값을 처리했고 기존 검사는 변경하지 않았다. 기존 Planning 전체 fixture61실패와 별개의 D 변경 회귀다. R2의 출력 발행 계약과 원래 취소 계약을 다시 검사한다.

## 지도 안의 후보 확장

기존 최대0.6m 후보와 기본 동작을 유지한다. 새 `phase_d_lane_clearance_maximum_offset_m`와 D90 프로필에서만 최대0.8m까지 탐색한다. 이는 경로 후보 영역의 확장이며 차체·경계 여유나 안전 한도의 완화가 아니다. 원래 지도·C3·B2와 실제 차체+추적 여유0.15m로 인접 차선 유지 구간101개 sweep씩 검사한 결과0.6/0.65/0.7/0.75/0.8/0.85/1.0m 모두 해당 오프라인 검사를 통과했다(`d89-lane-room-original-map-full-body-sweeps-r1.json`). 전체 C2·복귀·PP·현재 장애물·시간 예측 통과는 별도로 필요하다.

새 후보도 기존 전체 지도/차체/조향/횡가속도·후방 광선·현재 충돌·미래 충돌·평행0.7m·복귀8m 검사에 모두 통과해야 한다. 차선 변경 길이는 이동량에 맞춰 더 길게 예약한다. D89의 직선 준비6m와 D88 추적을 명시적으로 재사용한다. 고정 센서 설치·모델·주기·토픽 및 기존 v61/A/B/C 프로필은 바꾸지 않는다.

## 보존과 실행

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. R2 고정 실행본은 `d90_queued_source_runtime_r2/`, 지문은 `0e9b588e3bad79656e545c17c0fe999ac194a68464c63d24997df49ccbe3cc2d`다. 원본 기반 만료 재현, 발행 순서 분석, R1 실패 및 R2 검사/빌드/19개 보정/native SHA와 코드·프로필 묶음을 보존한다. 묶음·복원 명령은 `d90-frozen-runtime-package-receipt-r2.json`에 있다. 고정 R2 선정931검사165.07초, 취소·발행 집중122검사 및 발행 계약35검사,2패키지 빌드1.27초를 통과했다.19개 보정/native SHA를 유지했다. [검증 파일 SHA 색인](validation/s4_d_d90_checkpoint_evidence.json)을 보존했다. 실제 검증에 통과했다고 미리 선언하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d90_queued_source_runtime_r2:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_queued_source_d90.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

기존 스택과 중복 실행하지 않는다. 최종 고정 코드의 회귀·소켓·브레이크 ACK·정지90초가 통과해야 동일 실패 배치를 재시험한다. 실제3배치 추월·복귀, 기대 추종, 정적 Lane/Offset/자연 복귀, 최종 회귀·독립 안전 감사가 모두 통과해야 별도 D 완료 커밋을 만든다. 이후 사용 완료 자료 삭제와 E→F→통합 순서를 따른다. 원본 삭제와 직접 재생 불가 고지는 [정리 정책](s4_experiment_data_retirement.md)에 따르며 미해결 D 원본은 유지한다. Git push는 하지 않는다.
