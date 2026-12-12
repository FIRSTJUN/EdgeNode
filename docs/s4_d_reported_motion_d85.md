# D85 보고 속도와 source 시간의 단위 일치 실험 — D 미완료

2026-11-22 최신 실제 결과: R2의 같은 배치 실제 주행은 약5.9초의 source HOLD로 실패했고, 기록 중 압축을 끈 R3도13.205836초의 새 source HOLD로 실패했다. 두 경우 모두 실제 정지·비활성·원래 장면 복구·bag 종료0을 확인했으며 추월/복귀 성공으로 세지 않는다. R3은 같은 `c37bdbed…c899bc94` 코드·동일 센서/프로필을 사용했고 새 정지90초는847source/최대0.309초/READY100%/새HOLD0이었다. 실제 최고21.186688km/h였지만 동적 진입은0회다. 압축만을 원인으로 확정하지 않는다.

R3 실패 전후 원본에서 raw main/roof 및 각 Perception source 최대 간격은0.156–0.157초, tracking health는0.223초였지만 완성 atomic frame과 Planning 입력은0.683초였다. 같은 시점의 tracking reason=`D_FIXED_SENSOR_PAIR_INVALID`가 완성 프레임 발행을 막았다. source0.603211초에서 정지한 기존0.6초 검사는 유지한다. `status_callback_delay_sec`라는 기존 진단 필드는 실제 callback 실행 시간 자체가 아니므로 이를 단독 병목으로 해석하지 않는다. 정확한 예외는 [D86 관측 기록](s4_d_pair_diagnostic_d86.md)에서 추적한다. 현재 D는 미완료이며 E/F는 미착수다.

사용 완료 원본 보존 정책은2026-11-22 사용자 지시로 변경됐다. [실제 데이터 정리](s4_experiment_data_retirement.md)에 따라 완료 v61/A/B/C bag304개 데이터 파일을 실제 삭제했고 약156.8GB를 확보했다. 해당 bag은 직접 재생할 수 없다. 미해결 D85/R3의 원본은 분석·수정 검증이 끝날 때까지 유지하며, 아래 과거 D 보존/복원 기록은 그 원본이 남아 있는 동안의 설명이다.

최신 실행 후보는 R2 고정 지문 `c37bdbed9b26a1c39dbbd20670563e1a0f0521b9e8018c1b21fe7a73c899bc94`다. R1 비활성 기동·실제 brake0.8→0.65 ACK는 통과했으나, 정적 검토에서 reset 직후 null source 경계 오류를 발견하여 출발 없이 실제 정지/Ctrl0 확인 후 종료했다. 보존된 R1의 오프라인 오류 재현은 `d85-null-source-reproduction-r1.json`이다. R2는 유효한 양의 정수 source가 없으면 측정 불가(None)를 반환하는 한 줄 guard만 더했다. invalid/null6개를 포함한 선정857개가161.53초에 통과했고2패키지 빌드도 통과했다. 원본 R1과 모든 결과를 유지한다. R2는 비활성 단일 스택·actual ACK/getsockopt·엄격90초 검증 이후에만 실제 동일 배치를 주행할 후보이며 아직 D 완료가 아니다.

기준 보존 커밋은 D84 WIP `65c6bd09a18c530ed2288c76cc5772d26c82dd05`이며 사용자 지정 D78 `717ac766b1ad27b8b73c601aded91061fbb42c19`에서 이어진다. D 완료가 아니며 E/F는 시작하지 않았다. v61/A/B/C 완료 코드·프로필·지도·경로·증거, 사용자 고정5센서와 source0.5/0.6초·차체/경계/충돌/조향/횡가속도·복귀8m 기준은 유지한다. 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다.

## D84의 서로 다른 실패

정지 수신·RPC 운영 검사는 통과했지만 같은 실패 배치의 실제 주행에서는 추월하지 못했다. NORMAL에서 최고20.820428km/h 후 timed conflict가 진입을 거부했고, 약15초부터 잔류 정적 표면에 따른 불필요한 감속·정지가 먼저 발생했다. 저장 감시 중단은25.4초다. [D84 실제 기록](s4_d_rpc_admission_d84.md)을 따른다. 센서 신선도 통과를 동적 주행 통과로 확대하지 않는다.

## 관측된 단위 차이와 명시적 보정

원본 source 위치 차분으로 구한 C 추적 속도와 Ego가 보고하는 속도의 시간 단위가 달랐다. D84의 같은 구간에서 위치 이동거리를 보고 속도의 사다리꼴 적분으로 나눈 값은 Ego0.738529/NPC0.739318,128개 짝의 상관0.983265였다(`d85-d84-common-kinematic-rate-correlation-r2.json`). SDK는 사후 비교에만 썼다. ROS Ego 입력만 사용한120구간 중앙값은0.731581이었다(`d85-d84-ros-only-kinematic-rate-r1.json`). FPS나 MORAI 설정의 정확한 원인을 확인했다고 주장하지 않는다. 기존 C는 source 초 기준의 위치/속도 계약을 유지하며 그 완료 결과를 실패로 바꾸지 않는다.

새 `kinematic_time.py`는 ROS Ego의 원래 source 시각·위치·보고 속도를 같은 실제 구간에서 적분한다. 0.25초보다 큰 보간 간격·stationary·누락·외삽은 허용하지 않는다. 약0.3–0.9초의 원본 구간에서 얻은 비율과 측정 산포·양자화 불확실성만 추가 metadata로 발행한다. 원본 source timestamp·C 절대 속도·공분산·상태를 변경하지 않는다.

`reported_time.py`는 D planner 내부의 파생 뷰에서 속도/속도 공분산을 Ego 보고 속도와 같은 단위로 변환한다. 지난 source age에는 원래 source 속도를 쓰고, 앞으로의 보고 시간에는 변환 속도를 쓴다. 변환 불확실성을 더하며 원래 위치 예측 ellipse보다 어느 방향에서도 좁아지지 않게 한다. 가속 std1.5/횡방향0.15와2sigma·차량 크기·간격은 유지한다. 추월 전 보정이 입증되지 않으면 검사된 저속 추종으로 준비하고, 기동 중 상실되면 안전 정지한다. 원본 SceneMemory provider는 source 단위 그대로다.

오프라인 비교106개에서 같은 SDK 보고 속도 단위에 대한 절대 오차 중앙값은0.744584→0.139964m/s, p95는1.011133→0.410695m/s였다(`d85-reported-time-source-view-replay-r1.json`). 원본 tracker publication 이전 ROS source 자료만 사용했지만 당시 callback 수신 순서 전체를 재구성하지 못했으므로 실제 주행 성과로 세지 않는다.

## 작은 이동 차체 표면과 정적 기억

`ancillary_surfaces.py`는 새 source에서 사용 가능·MOVING·도로 방향에 맞는 승용차 prior 안에 작은 조각(양 축0.75m 이하)이 완전히 들어오고 소유 후보가 정확히1개인 경우에만 source 소유권을 추가한다. prior 확장은0이다. roof/main 물리 source±20ms와 실제 role을 별도 기록한다. 원시 충돌 점·현재 충돌 검사·KF 상태·기존에 확인된 정적 물체는 그대로다. 오래되거나 정적·UNKNOWN·모호·경계를 걸친 조각은 정적 관측으로 남는다. 현재 source 표면이 물리적으로 부모 표면과 접촉했다는 주장은 하지 않는다.

D84 입력 replay에서 전방 ghost를 만들던 작은 조각을 구분했고20초의 static gap은2.63→6.51m, 현재 raw gap은6.56m였다. replay는 보존 preflight부터 시작하므로 더 오래된 모든 내부 상태를 재현했다고 주장하지 않는다. 기존 confirmed static wall이 이후 가려져도 유지되는 검사를 포함해 검증한다. 실제 동일 배치 시험은 별도 필수다.

## 선택과 기본 버전 분리

기존 D `planning_20.yaml`, `tracking.yaml`, `tracking_adaptive_velocity.yaml`을 덮어쓰지 않는다. 새 프로필은 `config/s4_d/planning_reported_time_d85.yaml`과 `tracking_reported_time_d85.yaml`이다. 각각 읽기 전용 `phase_d_reported_motion_time_enabled=true`, `d_kinematic_time_basis=ROS_EGO_POSITION_REPORTED_SPEED_INTEGRAL_V1`, `d_source_body_part_ownership=SOURCE_CONTAINED_MOVING_BODY_ANCILLARY_V1`를 선택한다. 기존 Launch 기본은 바꾸지 않으며 별도 보고 속도 callback도 새 프로필에서만 구독한다.

아래는 검증용 정지 기동 명령이다. 실제 고정 런타임·지문·실제 파라미터·getsockopt·actuator ACK·엄격90초 수신 통과를 확인하기 전에 출발하지 않는다. 기존 소유 스택이 있으면 먼저 비활성/실제정지와 단일 제어를 확인한 뒤 그 소유 스택만 종료한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d85_reported_motion_runtime_r2:$PYTHONPATH
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_reported_time_d85.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_reported_time_d85.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc
```

## 원본 증거와 저장 공간

사용자가 허용한 종료·실패 D 자료에만 `tools/s4_d_failed_archive_cas.py`를 적용한다. source별 complete byte blob의 동일 SHA 중복만 공유하고 TAR header/padding·gzip header/footer·zlib runtime까지 보존한다. 기존 압축본 전체 SHA와 크기의 독립 재구성을 두 번 확인하고 영수증/복원명령을 fsync한 뒤 중복 표현을 교체한다. `d85-repacked-closed-failed-d84-r1.json`은 기존1,222,705,384바이트를740,529,763바이트로 보존했다. 원본 archive SHA `85013d8acceb33108aaa6d6e09460909f8a95b311c709278b520ace9b48a2900`도 정확히 복원 가능하다. 원본 summary·기존 preservation receipt·manifest는 고치지 않는다. 복원은 기존 `tools/s4_d_closed_ray_preservation.py restore TRIAL --output NEW_EMPTY_DIRECTORY`를 그대로 지원한다. 교체 계획/진행은 `d85-failed-archive-repack-plan-r1.json`, `d85-failed-archive-repack-progress-r1.jsonl`이다. 성공D와v61/A/B/C 자료는 대상에서 제외한다.

앞으로의 D 시험은 `--evidence-format native_compact`에서만 처음부터 rosbag2 split FILE-zstd와 exact-source CAS를 사용한다. 기존 기록 형식 기본은 `legacy`다. recorder에만 적용하는 `s4_bag_file_verification.c`가 SQLite 임시 원본 제거 전에 원본 SHA와 전체 zstd decode SHA를 비교해 fsync journal을 남긴다. 불일치하면 원본 제거를 거부한다. 종료 뒤 `s4_native_bag.py`가 모든 청크와 metadata/topic message 수를 독립 검증한다. 원본 메시지·source stamp·CDR padding까지 압축 전후 동일하게 보존한다. 게시자가 직렬화한 CDR padding과 수신자가 받은 padding 자체가 같다는 주장은 하지 않는다. 격리 ROS domain113/50개 String/8청크 시험에서 전 SQLite 바이트와 payload·message 수가 일치했다(`d85-native-file-compression-contract-r3/`). MORAI/control 입력 시험과 구분한다. bounded streaming decode·새 CAS 원본 복원·손상/과대자료 거절·성공/open D 제외·native hook 범위/불일치 보존 검사도 포함한다.

고정 런타임은 `d85_reported_motion_runtime_r1/`, 결합 지문은 `f93d7f20d0e1c0cc6d7c0a00ce46f8679484d1fc4388570139c785b66ab8ad20`이다. `d85-frozen-runtime-package-receipt-r1.json`과 소스/프로필 tar 묶음은 실행 파일·SHA·복원명령을 보존한다. 기존 보정/native19개는 `d85-preserved-calibration-native-files-r1.json`에서 모두 같은 SHA다. 같은 고정 복사본에서 D84 선정812개+신규39개=851개 회귀가176.36초에 통과했다(`d85-selected-regressions-r3.xml`, 실행 argv는 같은 접두사의 `-command.json`). 별도 계약40개에는 기존 계약1개가 중복 포함되므로851에 더하지 않는다. 두 패키지 빌드는1.63초에 통과했다(`d85-build-r1.log`).

별도 추가 전체 범위 검사 R2는1130개 처리 중 기존 `test_path_following_node.PlanningNodeTest` fixture61개가 실패해 인터럽트했다. 전체 검사 통과로 표시하지 않는다. D85를 로드하지 않은 D84 환경의 단일 재현도 같은 실패다. Mock fixture에 `config`가 없어 예외가 났고 fallback `stop()`도 dict 대신Mock을 반환하여 TypeError가 이어졌다(`d85-unchanged-planning-fixture-cause-r1.json`, baseline XML/log). 해당 Planning 소스/테스트는 보존 기준과 diff가 없다. 완료 소스를 바꾸어 이 fixture 오류를 숨기지 않았다. 선정851개의 통과와 별도 기존 fixture 실패를 구분한다.

실제 수신/추월의 최종 상태는 이후 실행 영수증으로 판정하며, 이 오프라인 문서만으로 D 완료를 선언하지 않는다. 기존 D84 스택을 정지한 뒤 실제 P단·브레이크·Ctrl0을 재확인한 증거는 `d85-offline-safe-state-r1.json`이다. Git push는 하지 않는다.

## 기존 수신 결과와 나란히 비교

원본 SHA·실제 main/fallback 프로필·중복 없는 HOLD 사건 수는 `d85-prior-transport-comparison-r1.json`에 있다. 각 시험 안의 지문/설정은 고정됐지만 버전 사이에는 코드·운영 조건도 다르므로 버퍼만 바꾼 인과 실험으로 해석하지 않는다. 모든 아래 정지 시험의 READY는100%였어도 새HOLD 또는 최대 간격 위반은 실패다. D78/79의 `dds_receive_8m.xml` 결과를 보존했고 이후 D 전용 UDP-only 선택은 기본 전송 설정을 바꾸지 않는다.

| 원본 시험 | 선택 전송/수신 요청 | source 수 | 최대 간격(s) | 새HOLD 사건 | 정지 판정 |
| --- | --- | ---: | ---: | ---: | --- |
| D77 diverse R1 | SHM64MiB + UDP208KiB, fallback UDP208KiB | 774 | 0.338 | 0 | 통과 |
| D78 R1 | dds_receive_8m, 요청8MiB | 826 | 0.325 | 1 | 실패 |
| D78 R2 | dds_receive_8m, 요청8MiB | 802 | 0.329 | 0 | 통과 |
| D79 R1 | dds_receive_8m, 요청8MiB | 841 | 0.328 | 2 | 실패 |
| D79 low R2 | dds_receive_8m, 요청8MiB | 810 | 0.332 | 1 | 실패 |
| D81 R1 | D UDP-only8MiB | 855 | 0.347 | 0 | 통과 |
| D83 R1 | D UDP-only8MiB | 845 | 0.358 | 0 | 실패 |
| D83 R2 | D UDP-only8MiB | 848 | 0.285 | 0 | 통과 |
| D84 R1 | D UDP-only8MiB + 직렬 RPC admission | 852 | 0.283 | 0 | 통과 |

정지 통과와 실제 주행 통과도 구분한다. 예를 들어 D84는 정지 통과 후 실제 동적 진입을 거절하고 불필요하게 감속·정지했으므로 미완료다. 8MiB만으로 D가 해결됐다고 선언하지 않는다.
