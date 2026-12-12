# D91 지도 준비·현재 속도 검증·정상 경로 인계 — 실제 실패, D 미완료

작업은 `1201af8`에서 이어진 `s4-finish`의 D 전용 개발이며 착수 HEAD는 `a7649872d33a3cc4d8384deffeea9527d664732b`다. D90 실제 실패와 원본을 보존한다. v61/A/B/C 완료 소스·프로필, 센서 설치값과 0.5/0.6초 원본 안전 기준은 변경하지 않았다. E/F는 미착수다.

## 실제 동일 배치 결과

미완료 보존 커밋 `cf447af966b51bc6be19c030aa04d5c1ac4f9ade`의 고정 실행본으로 실제11프로세스 소켓16MiB와 브레이크 ACK를 확인했다. 새 정지90초는848결합source·최대0.312초·READY100%·새HOLD0으로 통과했다. 실제 파라미터와 지문·19개 센서/보정/native SHA·제어1개도 확인했다.

그러나 `d91_warmup_fixed_start5_npc25_k5_pass20_r1`은 A301 출발5m·선행 K5 25m·선행10km/h·Ego20km/h에서 최고21.088949km/h였지만 NORMAL에 머물러 실패했다. 준비 경로의 전체 지도·차체 검사와 복귀 이후 제어 예측은 통과했고, 약8.18초에는 최신 명목 완료 공간도 증명됐다. 당시 미래1.7초 차체 간격0.002226m로0.4m 안전 여유를 만족하지 못해 실제 진입은 거절했다. 다른 시각에는 최신 공간 부족·추적 준비·준비 구간 소비가 거절 원인이었다. 계획을 미리 준비한 것과 실행 허가를 구분한다.

약20.30초에는 별도 `SENSOR_SOURCE_STALE`(age0.601265151초)로 안전 정지했다. 독립6종 감사에서 충돌·예기치 않은 빈 경로·금지 경계·물리 C3·도로 포함 미증명0, 새센서HOLD1로 실패했다. bag과 ray 기록 종료코드0·장면복원·실제정지·비활성·브레이크0.65·제어1을 확인한 뒤 소유스택을 종료했고 제어0을 확인했다. `d91-owned-stop-after-actual-r1.json`에 남겼다. 후속 [D92 수신 큐 수정](s4_d_epoch_ingress_d92.md)은 이 실패를 승계하지 않고 같은 배치를 새로 검증한다.

## 원인과 변경

D90은 원래 지도에서 허용된 약143.02m 안에 차선 변경·통과·복귀와 이후 정상 주행 미리보기까지 모두 넣도록 제한했다. 낮은 초기 속도의 명목 완료 예측이 경로 준비 자체도 막았다. 실제 최신 속도를 사용해 지도 준비만 분리한 첫 오프라인 검토에서도 535후보 중 추적 품질·준비 거리·완료 공간을 모두 만족하는 후보는0이었다. 준비 시점만 바꾸는 것으로 해결했다고 판단하지 않았다.

새 `phase_d_independent_warmup_geometry`는 기본 꺼짐이다. D91 프로필에서만 지도 경로를 추적 준비 중 미리 계산한다. 준비 결과에는 주행 권한이 없고, 추적25프레임·속도 표준편차0.3m/s 이하가 된 뒤 최신 실제 위치·속도·선행 차량 상한 속도로 동일한 고정 복귀 위치 안에서 완료할 수 있는지 다시 검사한다. 기존 가속 예약0.8m/s², source 불확실성0.6초, 원래 위치 공분산·속도 불확실성, HOLD2초와 복귀8m를 유지한다. 소비된 준비 구간은 폐기한다. 기존 현재 차체·지도·PP·후방 광선·미래 충돌·최종 source 검사는 전부 추가로 통과해야 한다.

새 `phase_d_native_global_handoff_m`는 기본0이며 D91에서만8m다. `native_handoff.py`는 인접 차선 허용 구간의 원래 차선 끝점과 현재 Global Path의 유일한 정확한 점이 일치할 때만 그 이후의 실제 경로점을 미리보기에 사용한다. 근처 차선으로 붙이거나 경유지를 생략하지 않는다. 차선 변경과 복귀는 기존 약143.02m 허용 구간 안에서 끝나야 한다. 추가8m는 복귀가 끝난 뒤 원래 정상 경로의 미리보기만 지원한다. 완전한 기존 미리보기 길이는 줄이지 않는다. 전체 경로의 원래 지도·차체 검사와 복귀 지점부터 정상 미리보기까지의 추가 제어 예측도 필요하다. 일치점 부재·중복·후속 경로 부재는 거절한다.

같은 D90 실제 기록과 당시 저장 Global Path를 사용한 두 번째 오프라인 검토는 535후보 중70개가 최신 속도·추적 품질·준비 거리·명목 완료 공간 조건을 만족했다. 이는 후방 관측·차체·지도·제어·미래 충돌 검사를 완료한 실제 주행 결과가 아니다. 기존 v61/A/B/C에는 새 모듈을 연결하지 않았다.

## 검증과 보존

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 경계·기존 계약107개는1.59초에 통과했다. 초안의 검사1건은 시험 선행 위치가 기존 경로에서도 통과하던 배치였으므로 실패 조건을 실제로 만드는 위치로 정정했다. 기존 안전 코드나 한도를 낮추지 않았다. 두 패키지 빌드는1.30초에 성공했다. 고정 실행본 선정 전체948검사는162.20초에 통과했다. 실제 동일 배치는 위와 같이 실패했으며 D 완료를 주장하지 않는다.

고정 실행본 `d91_warmup_native_runtime_r1/`의 지문은 `b674a4a1f538180614de0bac022a163c4df094e1dd32bed91b31a4b65664e754`다. 코드·프로필 묶음 SHA는 `896fcd175cb84bfed7704947e83679a10b871b5ad614edff55eaff9948658b58`이며 `d91-frozen-runtime-package-receipt-r1.json`에 복원 명령이 있다. 19개 센서·보정·native 파일 SHA를 유지했다. 원본 기반 분석은 `d91-original-d90-fresh-space-opportunities-r1.json`과 `d91-original-d90-native-handoff-opportunities-r2.json`에 분리했다. 아직 수정 검증이 끝나지 않은 D 원본은 삭제하지 않는다.

## 명시적 실행

기존 스택 종료와 실제 정지를 확인한 뒤 한 번만 기동한다. 실제 실험은 아래 고정 실행본과 프로필을 사용한다. 기본 Launch나 v61 프로필을 덮어쓰지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d91_warmup_native_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_warmup_geometry_d91.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

실제 소켓16MiB·브레이크 ACK·단일 제어와 엄격한 정지90초를 확인하기 전 출발하지 않는다. 실제 반복3배치·기대 추종·정적 Lane/Offset/자연 복귀·최종 회귀와 안전 감사가 모두 통과한 뒤에만 D 완료 커밋을 만든다. 이후 사용 완료 원본 정리와 E→F→통합을 순서대로 진행한다. push는 하지 않는다.
