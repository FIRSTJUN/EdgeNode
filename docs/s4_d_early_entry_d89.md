# D89 직선 준비 거리 분리 — 실제 검증 전, D 미완료

D88 실제 시험은 같은 차량의 중복 ID 문제를 수정했지만 차선 변경 중2초 예측 여유0.362240m가 기존0.4m 기준을 통과하지 못해 실패했다. 센서 HOLD와 구분한다. [D88 실제 결과](s4_d_source_association_d88.md)를 기준으로 이어서 작업하며 E/F는 시작하지 않는다.

## 변경과 한계

새 `phase_d_approach_distance_m`는 동적 회피 전의 직선 준비 거리를 선택한다. 기본값8m와 기존 프로필의 동작을 유지하며 새 `config/s4_d/planning_early_entry_d89.yaml`에서만6m를 선택한다. 차선 변경 C2 구간 길이는 줄이지 않는다. 전환 곡률·조향·횡가속도, 전체 경로·현재 차체·정적 기억, 미래 차량 충돌, source0.5/0.6초, 평행0.7m, 복귀8m와 최소2.5m의 남은 준비 거리 검사를 유지한다. 후방 관측 거리는 원래8m 준비 기준으로 계속 보수적으로 계산한다. 새 설정이 실제 문제를 해결했다고 미리 판정하지 않는다.

수정 전 비활성·실제정지·브레이크0.65와 소유 스택 종료/Ctrl0을 `d88-owned-stop-after-actual-r1.json`에서 확인했다. 고정 센서5개·19개 보정/native SHA와 v61/A/B/C 완료 소스·프로필은 유지한다. D88 추적 프로필을 명시적으로 재사용한다. 집중112검사1.56초와2패키지 빌드1.32초를 통과했고 고정 선정900검사161.81초를 통과했다. 정지90초·같은 실제 배치 재검증을 진행한다. [검증 파일 SHA 색인](validation/s4_d_d89_checkpoint_evidence.json)을 보존했다.

## 재현

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 고정 코드 `d89_early_entry_runtime_r1/`의 지문은 `95f765f797d3ade10047ca57f94925bba8ca400a4387f127a3379246ae86ce3a`이며 코드·프로필 묶음 및 복원 명령은 `d89-frozen-runtime-package-receipt-r1.json`에 있다. 기존 스택이 있으면 중복 실행하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d89_early_entry_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_early_entry_d89.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

동일 최종 지문의 실제3배치 추월·복귀, 기대 추종, 정적 Lane/Offset/자연 복귀, 최종 회귀·독립 안전 감사를 모두 통과해야 D 완료다. D 완료 후 사용 완료 대용량 원본 삭제·E→F→통합을 순서대로 수행한다. 사용 완료 원본 삭제와 재생 불가 고지는 [정리 정책](s4_experiment_data_retirement.md)을 따른다. Git push는 하지 않는다.
