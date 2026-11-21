# D93 새 원본 재확인과 정상 경로 미리보기 — D 미완료

D92의 실제 실패는 [D92 기록](s4_d_epoch_ingress_d92.md)에 보존했다. `s4-finish`에서 계속하며 D 완료 전 E/F는 시작하지 않는다. v61/A/B/C 완료 소스·프로필과 고정5센서·원래 지도·경로를 유지한다. 미해결 D 원본은 삭제하지 않는다.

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
