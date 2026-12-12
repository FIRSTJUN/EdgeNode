# D90 NORMAL 발행 시점과 경로 후보 분리 — 실제 실패, D 미완료

D89의 실제 실패를 [D89 결과](s4_d_early_entry_d89.md)에 추가했다. D는 아직 미완료이며 E/F는 미착수다. 작업은 `s4-finish`에서 이어가고 기존 완료 v61/A/B/C·고정센서·지도·경로를 유지한다.

## 실제 동일 배치 R2 결과

`d90_queued_fixed_start5_npc25_k5_pass20_r2`는 A301 출발5m·선행 K5 25m·선행10km/h·Ego20km/h로 실제 주행했다. 최고21.662184km/h였으나 NORMAL에 머물러 추월·복귀하지 못했다. 최대0.8m 후보는 평행 여유0.7m를 통과했지만 완결 경로 공간이 부족했다. 가장 짧은 명목 필요 길이144.78675m도 허용143.01684m를 넘었다. 마지막 약54.4초에는 별도 `SENSOR_SOURCE_STALE`(원본 age0.601318098초)로 안전 정지했다. 이를 회피 성공이나 단순 관측 시간 부족으로 처리하지 않는다.

6종 독립 감사는 충돌·예기치 않은 빈 경로·금지 경계·물리 C3·도로 포함 미증명0, 주행 중 새 센서 HOLD1로 실패했다. 실제로 새 원본을 기다리며 만료 NORMAL 계산을 취소한 사건1회도 기록됐다. 이것만으로 간헐 수신 문제의 해결을 주장하지 않는다. bag 종료코드0·metadata, 장면 복원, 실제 정지·비활성·브레이크0.65·제어1개 확인 후 소유 스택을 종료했다. 종료 뒤 제어 발행자0은 `d90-owned-stop-after-actual-r2.json`에 있다. 미해결 원본은 삭제하지 않는다.

후속 [D91 변경과 검증](s4_d_warmup_native_handoff_d91.md)은 지도 경로 준비와 최신 속도의 실행 허가, 복귀 이후 원래 Global Path 미리보기의 범위를 분리한다. D90 결과를 D91 성공으로 이전하지 않는다.

## 실제 정지 수신과 원인 분석 추가

R2 단일 스택에서11개 D 프로세스의 실제 소켓16MiB, 브레이크 ACK, 실제정지·비활성/Ctrl1과 실제 새 파라미터6m/0.8m/취소 선택을 확인했다. 첫 정지90초는851결합source·최대0.387초로 기준0.35초에 실패해 출발하지 않았다. READY100%·새HOLD0이라도 성공으로 바꾸지 않는다. 원본 main/roof 포인터는각853개·최대0.293초였고, roof 두 ROI만 source1795292728132000000의 `LOCALIZATION_UNAVAILABLE`을 기록했다. main의 fault_seq는0이었다. 수신 버퍼 미적용이나 전체 네트워크 단절로 이 결과를 분류하지 않는다.

추가 원본 IMU·Localization·세 ROI 기록을 수집한 정지 진단R3는848결합source·최대0.295초·READY100%·새HOLD0으로 통과했다. `d90_stationary_source_alignment_diagnostic_r3/` bag은 정상 종료했고 실주행하지 않았다. 이전 실패와 함께 유지한다. 이것만으로 간헐 source 문제의 수정 완료나 D 완료를 주장하지 않는다.

과거 실제 D87 원본의 같은 유형을 더 읽어보면 IMU/odom source1795288336040000000과 LiDAR source1795288336041000000은1ms 어긋나고, 다음 IMU는0.334초 뒤다. 원래 main/roof 포인터는 LiDAR source 후약17.6/13.3ms에 이미 도착했다. 실제 D 실행 프로필의 pose 보간 한도0.25초로는 이 사이를 보간할 수 없다. 원본 `d87-original-moving-pose-source-brackets-r2.json`에 IMU CDR·odom·Ego·포인터·ROI 실패를 연결했다. 이전 문서의0.2초 표기는 실행 프로필0.25초로 정정했다. IMU 입력 간격과 EKF 최대 predict dt0.2초는 서로 다른 기준이다. 이 원인을 숨기거나 센서·보간·source 한도를 변경하지 않았다.

새 정상90초 이후 모듈/프로필 불변과 현재 READY·정지·비활성·제어1을 다시 확인한 운영 입장은 `d90-post-analysis-stationary-admission-r3.json`에 기록했다. 첫2초 사전 관측의 상태 assertion은 출발 전에 실패했고 당시 세부 스냅샷이 없어 어떤 상태가 늦었는지는 확정하지 않는다. 모듈 차이0은 `d90-post-diagnostic-admission-mismatch-r3.json`, 연속 현재 상태는 `d90-post-diagnostic-current-preflight-r3.json`에 있다. 실패한 첫 정지 결과는 그대로 포함한 채, 정상 수신 운영 조건에서 동일 실제 배치로 경로 후보 변경을 시험한다. 모든 기존 안전 정지를 유지하고 간헐 source 문제 해결과 동적 회피 결과를 분리한다.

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
