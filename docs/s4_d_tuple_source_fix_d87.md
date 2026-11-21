# D87 내부 footprint tuple 형식 수정 — 실제 재검증 전, D 미완료

2026-11-22 D86의 동일 실제 MORAI 배치에서 `TypeError: can only concatenate tuple (not "list") to tuple`을 확인했다. traceback은 `TaggedPublisher.publish()` → `add_source_body_parts()`의 `source_footprints_raw + [piece]`를 가리킨다. generic `D_FIXED_SENSOR_PAIR_INVALID`에 가려졌던 D 전용 metadata 처리 오류다. 센서 설치값·수신 버퍼의 적용 실패로 분류하지 않는다.

## 실패와 재현 근거

출발을 차단한 정지 진단582관측에서는 발생하지 않았지만 실제 이동에서 작은 차체 조각이 소유권 대상이 될 때 재현됐다. `TaggedPublisher`는 C가 JSON으로 내보낸 list를 읽은 다음 내부 `observation.footprints` tuple을 다시 연결한다. JSON 기반 오프라인 replay에서 list만 검사해 이 경로를 놓쳤다. 이 tuple에 list를 더하면서 publication이 실패했고 완성 source frame이 끊겨 기존0.6초 검사가 정지시켰다. 상세9개 예외 기록은 `d86-confirmed-tuple-list-source-fault-r2.json`, 원본/실제 정지·복원은 `d86_pair_json_fixed_start5_npc25_k5_pass20_r2/`와 `d86-owned-stop-after-confirmed-tuple-fault-r2.json`이다. 실제 실패를 성공으로 바꾸지 않았다.

보존된 D86에 내부 collection/polygon list/tuple4조합과 실제 TaggedPublisher adapter1개를 추가해3실패/2통과를 재현했다(`d87-real-internal-tuple-reproduction-before.xml`). 재현 결과를 먼저 남기고 실제 비활성·정지·소유 스택 종료/Ctrl0 뒤 수정했다.

## 수정 범위

`ancillary_surfaces.py`의 연결부만 `list(owner['source_footprints_raw']) + [piece]`로 정규화한다. 내부 원본 tuple/기존 polygon은 변경하지 않는다. 현재 raw collision points, 상태·절대 속도·공분산·source timestamp·관측 소유 조건·0.75m 크기·prior 확장0·유일 소유·기존 static wall 기억·source0.5/0.6초·차체/충돌/경계/조향/횡가속도·복귀8m 기준은 유지한다. 안전 검사를 제거하거나 오래된 source의 시각을 새로 쓰지 않는다. v61/A/B/C 완료 소스·프로필과 고정5센서는 변경하지 않았다.

수정 후 집중 계약48개가0.32초에 통과했고, 고정 코드의 선정880개는163.95초에 통과했다.2패키지 빌드1.36초, 기존19개 보정/native 파일 SHA 일치를 확인했다. 전용 package를 수정했으며 기존 기본 Launch와 완료 프로필을 덮어쓰지 않는다. 진단은 계속 켜서 재발을 확인하고 압축 wire 초안은 선택하지 않는다.

고정 실행 복사본은 `d87_tuple_source_runtime_r1/`, 지문은 `79afd9a474400f83b4473a2b737b03d940432d155dce4076ea393da80247b978`이다. SHA/소스·프로필 tar/복원명령은 `d87-frozen-runtime-package-receipt-r1.json`과 `d87-frozen-source-manifest-r1.json`에 있다. 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다.

## 다음 실제 검증

고정 코드에서 실제 파라미터·지문·11프로세스 getsockopt/동일 inode16MiB·브레이크 ACK·Ctrl1·실제 정지와 엄격90초를 확인한 뒤 동일 A301 start5/NPC25/K5/선행10·Ego20 배치를 먼저 재시험한다. 이어 같은 최종 지문의3배치 추월/복귀·NORMAL 실제/목표18km/h 이상3초, 기대 추종, 정적Lane/Offset/자연복귀 실제 회귀와 독립 안전·원본·복귀 간격 감사를 모두 통과해야 D 완료다. 이 문서의 회귀 통과만으로 실제 수정 검증이나 D 완료를 선언하지 않는다. E/F는 미착수다.

현재 정지 기동 선택은 아래와 같다. 기존 스택이 있으면 중복 실행하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d87_tuple_source_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_reported_time_d85.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_pair_diagnostic_d86.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

사용 완료 원본은 새 사용자 정책에 따라 분석/수정 검증 후 실제 삭제한다. 이미 완료v61/A/B/C bag304개 약156.8GB를 삭제했고 실행 자원과 최종 결과를 유지했다. 미해결 D 원본은 현재 보호한다. [삭제·재생 불가 기록](s4_experiment_data_retirement.md)을 따른다. 로컬 WIP/완료 커밋을 구분하고 Git push는 하지 않는다.
