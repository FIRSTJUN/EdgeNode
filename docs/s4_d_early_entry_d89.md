# D89 직선 준비 거리 분리 — 실제 재검증 실패, D 미완료

## 실제 결과 추가

보존 커밋 `38de1ba`의 고정 지문으로11개 D 프로세스의 소켓16MiB, 브레이크 ACK, 실제정지·비활성/Ctrl1을 확인했다. 정지90초는852source·최대0.295초·READY100%·새HOLD0으로 통과했다. 동일 A301 start5/NPC25·K5 선행10/Ego20km/h 실제 시험 `d89_early_fixed_start5_npc25_k5_pass20_r1/`은 최고21.347707km/h였지만 NORMAL에서 진입하지 못해 실패했다. 감독 시간은 전체 약140m의 추월·복귀와 NORMAL3초를 관측하도록35→60초로 늘렸다. 차량 안전 시간·배치·목표 속도는 바꾸지 않았다.

초기에는 평행 여유 약0.689m가 기존0.7m 기준을 통과하지 못했다. 이후 일부 통과한 시점에는 복귀 필요 거리179.93m가 지도 지지 길이143.02m보다 길어 보류했다. 따라서 이 시험으로 준비 거리6m의 효과가 실제 입증됐다고 주장하지 않는다. 약23.40초에는 별도의 새 source HOLD가 발생했다. 같은 시각 원본 main/roof 최대 간격은0.326/0.327초였고, 원본 Perception과 추적은 READY로 갱신되고 있었다. 뒤늦은 `D_SOURCE_EGO_SPEED_UNPAIRED`는 HOLD 이후이므로 첫 정지의 원인으로 소급하지 않는다.

정지 당시 검사한 입력은 source age0.605335초였다. 다른 수신기의 원본 기록에는 기존 source보다0.266초 새롭고 age0.339335초인 완성 프레임이 이미 있었다. 같은 원본 guard에 이전 순서를 재처리하면 만료를, 새 원본을 실제로 입장시키면 정상 신선도를 재현한다. 다만 다른 수신기의 기록만으로 Planning 자체의 DDS 큐에 당시 메시지가 존재했다고 단정하지 않는다. D90의 실제 take와 취소 기록으로 이 가설을 검증한다. 원본 `d89-late-hold-original-source-layers-r1.json`, `d90-original-expired-normal-reproduction-r1.json`에 source/digest를 보존했다.

발행 순서상23.3768초에 비어 있지 않은 경로가 나갔고, 최종 검사에서23.3955초 만료 정지가 발생했다. `d89-hold-publication-stage-forensics-r1.json`과 `d90-original-publication-fence-cause-r1.json`을 근거로 단순히 다음 입력을 읽어 기존 경로의 시각을 새로 만드는 접근은 사용하지 않는다. 차량 비활성·실제정지·장면복원과 소유 스택 종료/Ctrl0은 `d89-owned-stop-after-actual-r1.json`에 있다. 원본은 미해결 자료로 유지한다. 아래는 당시 구현 기록이다.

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
