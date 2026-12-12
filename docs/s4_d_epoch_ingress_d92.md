# D92 원본 전달 큐 정합 — 실제 실패, D 미완료

D91 고정948검사·두 패키지 빌드·정지90초 통과와 실제 실패를 [D91 기록](s4_d_warmup_native_handoff_d91.md)에 구분했다. D91 실제 주행은 추월·복귀0회이고 약20.30초에 source 안전 정지했다. 본 변경은 `s4-finish`에서 이어지는 D 전용 수신 처리다. 완료 v61/A/B/C와 고정센서·지도·Global Path를 유지하며 E/F는 미착수다.

## 실제 동일 배치 결과

미완료 보존 커밋 `6761aeb`의 고정 실행본에서 검출기3개와 조정기의 실제 원본 참조 큐2·지문,11프로세스의 실제 소켓16MiB, 브레이크 ACK·실제정지·비활성·제어1을 확인했다. 새 정지90초는851결합source·최대0.302초·READY100%·새HOLD0으로 통과했다.

`d92_epoch_fixed_start5_npc25_k5_pass20_r1`은 동일 A301 5m/K5 25m·선행10km/h·Ego20km/h에서 최고21.784259km/h였다. NORMAL에 머물러 추월·복귀하지 못했고 약30.4초에 새 DDS 입력 확인 후에도 Planning 출력의 수신 신선도가 충족되지 않아 감독 검사가 중단했다. 마지막 target/FSM/drive_status는약0.609초, Local Path는약0.598초 동안 갱신되지 않았다. 당시 센서는READY이고 최신 일치 source age는0.376초였으며 실제 주행 구간의 새 센서HOLD는0이었다. 감독 중단과 D91의 source 안전 정지를 구분한다. 이30초 결과만으로 간헐 센서 문제의 수정 완료를 주장하지 않는다.

독립6종 안전 사건은 모두0이지만 기능·출력 신선도 시험은 실패다. 마지막 NORMAL 검증은 원래 충돌·가시성 검사에약86ms가 들었고, 입력 예산 부족으로 계산을 보류하는 사건도 있었다. 원본에 `d92-actual-entry-and-freshness-forensics-r1.json`을 연결했다. 실제 명목 완료 공간을 정상 미리보기 길이별로 비교한 `d92-current-space-versus-native-preview-range-r1.json`은 실행 허가가 아닌 수치 검토다. bag/ray 종료코드0·장면복원·정지·비활성 확인 뒤 소유스택을 종료했고 제어0은 `d92-owned-stop-after-actual-r1.json`에 있다. 후속 [D93 수정](s4_d_source_retry_d93.md)으로 새로 검증한다.

## 원본 계층 분석

실제 roof source `1795296252524000000`은 직전 IMU/odom source `1795296252523000000`보다1ms 뒤였다. 다음 실제 IMU/odom까지0.270초여서 기존0.25초 보간은 거절했다. main의 해당 시각은 정확한 pose가 있었지만 roof 두 ROI는 `LOCALIZATION_UNAVAILABLE`이었다. 원시 main/roof 최대 간격0.350초, 완성 결합 source 간격0.564초와 기존 source age0.601265151초 안전 정지를 구분한다. 실제 원본 시각의 공백을 네트워크 미수신이나 Lattice 실행 실패로 바꾸어 기록하지 않는다.

별도로 D 조정기는 두 원본 시각을 동시에 처리 중으로 유지하지만 검출기의 내부 원본 참조 수신 큐는1개였다. 실제 main source `1795296252401000000`과 roof `1795296252402000000`은 원시 토픽에 존재했지만 조정기 전달에서 빠졌다. 앞선 시각의 rear 완료 응답은 없었고0.35초 처리 대기 제한이 만료됐다. 검사 중 완료 응답 대기 만료 수는13→15였다. 실제 DDS를 사용하고 소비 callback을 실행하지 않은 재현에서 깊이1은 먼저 보낸 원본을 잃고, 깊이2는 두 원본의 내용과 순서를 유지했다. 이 재현과 실제 시각 기록을 연결하되, 실제 검증 전 원인 전체가 해결됐다고 주장하지 않는다.

원본은 `d91-original-hold-source-chain-r1.json`, `d91-original-cloud-gap-versus-dispatch-r1.json`, `d91-source-layer-summary-r1.json`과 D91 시험 폴더에 있다. 실패 bag·ray·원본 CDR은 수정 검증이 끝나지 않아 삭제하지 않는다.

## 변경 범위

새 명시적 Launch 인자 `coordinated_reference_depth:=2`는 D 검출기 세 개의 내부 참조 수신 큐와 조정기 원본 참조 발행 큐를 기존 두 시각 처리 상한에 맞춘다. 기본값1에서는 기존 참조 endpoint를 교체하지 않는다. 새 기능은 `serialized_drain` 또는 `serialized_drain_fast_ground` 실행에서 사용한다. 일반 기본 Launch와 v61/A/B/C에는 연결하지 않았다.

원래 센서 토픽·설치·회전·모델·주기와 원본 CDR 내용·시각은 변경하지 않는다. 보간0.25초·pair 대기0.25초·source 진입0.15초·main/roof 차이20ms·처리0.35초·Planning source0.5/0.6초와 완성된 세 ROI만 허가하는 조건을 유지한다. 시각을 합치거나 새 시각으로 다시 찍지 않는다. D91 경로 및 최신 공간 검증은 동일하게 사용하며, 큐 변경이 추월 성공을 보장하지 않는다.

새 `epoch_ingress.py`는 선택한 노드에서 실제 참조 endpoint의 QoS depth·신뢰도·토픽과 실행 지문을 주기적으로 공개한다. 실제 준비 검사에서3개 검출기와 조정기의 실행 파라미터·실제 depth2·지문을 확인한다. 단일 제어와 실제 소켓16MiB·브레이크 ACK·정지90초 통과 후에만 같은 실패 배치를 재시험한다.

집중19검사1.75초, 추가 실행 진단6검사0.68초와 최종 두 패키지 빌드1.35초가 통과했다. 고정 실행본 전체954검사는165.54초에 통과했고 단일 스택의 실제 정지 수신 검증을 진행한다. 초안 검사1건은 초기 미수신 source 표현이 `None`이라는 잘못된 기대를 기존 구현의0으로 정정했다. 안전 코드는 그 때문에 변경하지 않았다. 기존 Planning fixture61실패는 완료 코드와 동일한 Mock 문제로 분류한 기존 원본 근거를 유지하며, 이 변경의 실제 실패와 섞지 않는다.

## 보존과 실행

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 고정 실행본은 `d92_two_epoch_runtime_r1/`, 지문은 `92e35658a3bf0ed25ea8d6b31b6b5548cdf61e25d3c60f12d7b00e2001feb3cc`다. 코드·Launch·프로필 묶음 SHA는 `71044b6cd3bd05fbc1a59d7365884838293ca2de9cab89706aa699d29956c05d`이며 `d92-frozen-runtime-package-receipt-r1.json`에 Launch SHA와 복원 명령이 있다. 센서·보정·native19파일 SHA를 유지했다. 실행 중 수정 소스를 읽지 않도록 고정 실행본을 앞에 둔다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d92_two_epoch_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_warmup_geometry_d91.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2
```

중복 스택을 실행하지 않는다. 실제 반복3배치·기대 추종·정적 Lane/Offset/자연 복귀·최종 안전 감사와 회귀검사까지 통과한 경우에만 D 완료 커밋을 만든다. D 완료 뒤 사용 완료 원본을 실제 삭제하고 E→F→통합을 진행한다. push는 하지 않는다.
