# D93 새 원본 재확인과 정상 경로 미리보기 — 실제 실패, D 미완료

D92의 실제 실패는 [D92 기록](s4_d_epoch_ingress_d92.md)에 보존했다. `s4-finish`에서 계속하며 D 완료 전 E/F는 시작하지 않는다. v61/A/B/C 완료 소스·프로필과 고정5센서·원래 지도·경로를 유지한다. 미해결 D 원본은 삭제하지 않는다.

## 실제 정지 수신과 동일 배치 결과

미완료 보존 커밋 `bf37e43`의959회귀·두 패키지 빌드 뒤, 실제11프로세스 소켓16MiB·내부 큐2·브레이크 ACK·실제 정지·비활성·제어1을 확인했다. 첫 정지90초는846결합source·최대0.667초, main/roof 포인터 최대0.492/0.493초, READY99.8762%로 실패해 출발하지 않았다. 측정 시작8.094초의 고유 새 HOLD1건과 같은 사건의 반복 관측1471회를 구분한다.

추가 원본 IMU·Localization·Ego·세 ROI·조정기·Planning 계층 진단은850결합source·최대0.321초·READY100%·새HOLD0으로 통과했고 bag 종료코드0을 확인했다. 원본 IMU/odom 최대 간격0.271초와 세 ROI/결합 최대0.321초를 직접 비교했다. 첫 실패와 원본을 유지하며 근본 해결로 선언하지 않았다. 같은 실행 지문·현재3초 새 원본28개/최대0.119초·비활성·정지·제어1을 다시 확인한 운영 입장은 `d93-post-analysis-stationary-admission-r2.json`에 있다.

그 조건의 `d93_retry_fixed_start5_npc25_k5_pass20_r1`은 동일 A301 5m/K5 25m·선행10km/h·Ego20km/h에서 최고21.021880km/h였지만 NORMAL에 머물렀고32.786초에 source 안전 정지로 실패했다. 최신 명목 공간은 증명된 시각이 있었으나 미래 여유0.049239m(1.9초) 또는0.355421m(1.7초)가0.4m 기준을 충족하지 못했다. 독립6종 감사에서 충돌·예기치 않은 빈 경로·금지 경계·물리 C3·도로 포함 미증명0, 새 센서HOLD1로 실패했다. bag/ray 종료코드0·장면복원·실제 정지·비활성 뒤 소유스택을 종료했고 제어0을 확인했다.

이번 마지막 정지 직전은 원본 공백이 원인이 아니었다. 원시 LiDAR 최대 간격0.129초·IMU/odom0.102초였지만 후방 ROI 처리 중앙값106.51ms와 완성 프레임 age약0.35초, 이후 결합/계획 전달 지연이 있었다. 기존 계산의 source age0.636209577초는0.6초 한도를 넘었고, 실제 대기 중인 다음 원본의 age0.527209577초도 취소 입장0.5초를 넘었다. 원래 callback에 새 메시지를 전달한 뒤 기존 정지 이유를 반환하므로 HOLD 기록의 matched source에는 새 원본이 남는다.0.527초라는 기록을0.6초 기준 완화/변경으로 해석하지 않는다. 이 분기는 `d93-original-expired-normal-queued-admission-replay-r1.json`에서 기존 코드로 재현했고 source를 다시 찍거나 안전 정지를 제거하지 않았다.

후속 [D94 계산 병목 수정](s4_d_native_support_d94.md)으로 새 고정 실행본과 같은 배치를 검증한다. 이 실패를 D94 성공으로 이전하지 않는다.

## 별도의 두 변경

입력 예산이 부족해 계산을 시작하지 못하면 기존 정상 주기까지 기다리면서 새 원본의 실행 기회를 놓칠 수 있었다. 새 읽기 전용 `phase_d_source_budget_retry_period_sec`는 기본0으로 꺼져 있다. D93 프로필에서만0.02초를 선택한다. 입력 예산 보류나 원래 선택 계산 취소가 발생한 뒤에만 다음 확인 간격을20ms로 정한다. 정상 계산 뒤에는 기존 주기를 유지한다. 한 callback 안에서 반복 실행하지 않으며 원래 센서·차체·지도·미래 위험 검사를 통과한 결과만 발행한다. 이전 명령을 재발행하거나 source/header를 새로 찍지 않는다. 단일 상태 callback과 RPC 실행 간격을 유지하고, 실제 오류는 기존 정지 판단으로 보낸다.

정상 Global Path 미리보기는 D91의 정확한 후속점 방식 그대로 최대12m까지 확보한다. 기존8m 프로필은 덮어쓰지 않는다. 추가 길이는 복귀 뒤 원래 Global Path에만 사용한다. 복귀 종료점 앞의 차체 전체가 기존 paired 구간에 남도록 `차축 종료점 + wheelbase + front overhang + 0.5m`도 허용 구간 안에 들어와야 한다는 제한을 추가했다. 원래 전체 미리보기 길이·C2 경로·지도·차체·제어 예측·평행0.7m·실제 복귀8m·센서0.5/0.6초를 유지한다. 이 변경은 차선 변경 허용 영역 확장이 아니다.

D92의 실제 최신 명목 공간 metadata에서는 정상 미리보기12m일 때12초 이전의6개 시점이 공간 조건을 만족할 수 있었고 최초는약4.607초였다. 기존8m에서 부족했던 약0.263m를 확인했다. 이는 새 경로의 지도·차체·PP·후방·시간 위험 검사가 아니며 실제 진입 성공을 뜻하지 않는다. 새 고정 실행본으로 이를 다시 검사한다.

집중112검사1.51초가 통과했다. 고정 실행본 선정959검사는164.25초에 통과했고 두 패키지 빌드도1.29초에 성공했다. 실제 정지 수신과 동일 MORAI 배치는 각각 새 결과로 기록한다. D93 자체는 미완료다.

## 고정 실행본과 재현

결과 루트 `/workspace/local_data/s4_d_fixed_sensor_20261120/`, 고정 코드 `d93_source_retry_runtime_r1/`, 지문 `b98be9362b4e2bbf729d2b611508b77b4928177c1b1349a15240405f5b7c3c7d`다. 코드·Launch·프로필 묶음 SHA는 `cf6234e84cba2f39d85e6abb651cd8b8cb3dca20c2cc69d48681797911f90e09`이고 `d93-frozen-runtime-package-receipt-r1.json`에 복원 명령과 Launch SHA가 있다. 센서/보정/native19파일 SHA를 보존했다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d93_source_retry_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_source_retry_d93.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2
```

기존 스택 종료와 실제 정지 확인 뒤 한 번만 기동한다. 실제 소켓16MiB·내부 큐2·브레이크 ACK·단일 제어와 엄격한 정지90초 통과 전 출발하지 않는다. 동일 실제 배치·반복3개·기대 추종·정적 Lane/Offset/자연 복귀·최종 안전 감사와 회귀검사를 모두 통과해야 D 완료 커밋을 만든다. D 완료 뒤 사용 완료 원본 삭제와 E→F→통합을 순서대로 진행한다. push는 하지 않는다.
