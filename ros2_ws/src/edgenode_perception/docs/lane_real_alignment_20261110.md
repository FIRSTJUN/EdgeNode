# 실제 MORAI 차선 차단 분석 및 로컬 패스 정합 진단

2026-11-10, planning. 새 브랜치·커밋·푸시 없음. Localization/Planning/Control/APF와 `/ctrl_cmd` 코드는 이번 작업에서 수정하지 않았다. 이미 존재하던 작업 트리 변경을 유지했다. 기준선·폭·EDLines의 검증 기준도 변경하지 않았다.

실제 가상선 성공은 **0건**이며, 보정·BEV 미터 오차·실제 map 정합 정확도는 아직 **UNKNOWN**이다. 구현 및 테스트가 실제 측정 정확도의 입증을 대신하지 않는다.

## 실제 14프레임 차단 원인

기존 release_sequence의 361개 원본 영상 SHA-256을 전부 대조했다. 347개 양쪽 관측, 14개 왼쪽 단일 관측이다. 아래 index는 manifest의 **0부터 시작하는 순번**, 폭 source frame은 기존 알고리즘의 **1부터 시작하는 처리 번호**다. 예를 들어 index 14의 source 14는 바로 전 영상 index 13이다.

14개 전부 `REFERENCE_NORMAL_OFFSET_NOT_SUPPORTED_BY_OBSERVED_PAIR`다. 기준선은 left/ELIGIBLE, EDLines 일치, 폭 VALID이며 허용된 normal-offset reference side 목록은 비어 있다. 폭을 배운 관측 페어에서 왼쪽 기준선을 법선 이동한 결과의 반대 경계 재현 오차 비율이 허용값 0.15를 초과한다.

| 영상 index | 기준선 score | 연속 hits | 폭 source frame | 폭 나이(frame) | 왼쪽 재현 오차/폭 |
|---:|---:|---:|---:|---:|---:|
| 14 | .886 | 15 | 14 | 1 | .905871 |
| 21 | .866 | 22 | 21 | 1 | .905685 |
| 77 | .885 | 78 | 77 | 1 | .905968 |
| 78 | .889 | 79 | 77 | 2 | .905968 |
| 115 | .891 | 116 | 115 | 1 | .906596 |
| 164 | .882 | 165 | 164 | 1 | .906142 |
| 166 | .886 | 167 | 164 | 3 | .906142 |
| 197 | .886 | 198 | 197 | 1 | .905832 |
| 257 | .889 | 258 | 257 | 1 | .905840 |
| 271 | .859 | 272 | 271 | 1 | .906284 |
| 295 | .885 | 296 | 295 | 1 | .907481 |
| 303 | .885 | 304 | 303 | 1 | .906490 |
| 320 | .887 | 321 | 320 | 1 | .906080 |
| 347 | .870 | 348 | 347 | 1 | .906196 |

각 프레임의 상세 근거는 `local_data/lane_real_alignment/audit/blocked_frames.json`에 저장했다: 원본 경로·SHA, paint/ED score, chain ID·RMS·방향차, 관측 범위, 시간 연속성, 폭 profile·source·age·양쪽 재현 오차 및 폭 기하 판정 전체를 포함한다. score는 확률이 아니다.

- 기준선 신뢰도 부족: 0/14. 다중 근거 후보가 모두 ELIGIBLE이다.
- 유효 폭 이력 부족: 0/14. 모두 VALID이며 기본 폭 사용 없음.
- EDLines 기하 불일치: 0/14. 현재 선택 후보의 판정에 해당 사유 없음.
- 연석 의심: 0/14. 검출기의 nonroad suspicion이 없다는 뜻이며 실제 연석 부재의 정답은 아니다.
- 관측 범위 부족: 0/14. 후보의 최소 관측/ED 공통 지지 조건 통과.
- 폭 만료: 0/14. 나이는 1–3 처리 프레임, 약 .049–.158초. 이 초 값은 과거 replay 처리 monotonic clock이며 실제 영상 간격으로 해석하지 않는다.
- 기타: 14/14, **관측 페어에서 법선 오프셋 재현 실패**. 이후 ROI/접힘/기준선 이동 검사는 이 반환 이후라 평가되지 않았다. 모든 후속 조건 통과라는 의미가 아니다.

픽셀 평면은 원근 영상이다. 이 평면의 유클리드 법선 폭으로 반대 차선을 재현할 수 있다는 보장은 없다. 이것이 수치와 부합하는 설명이지만 보정된 노면에서의 재검증 전에는 최종 원인으로 확정하지 않는다. 각 프레임에 필요한 추가 증거는 검증된 영상→노면 보정, 폭 source 페어와 현재 영상의 독립 좌/우 경계 라벨, ego 이동 및 시각 정보다. 재현 기준을 완화하거나 수평 이동으로 대체하지 않았다.

## 실제 차선·가상선 평가 자료

`audit/review_queue.json`에 14개 단일 관측과 12개 독립 장면의 원본 SHA, 후보 근거, 오버레이 경로, 좌/우 실제 차선·곡선·가림·문자·연석 UNKNOWN 라벨, 정답 polyline·평가자 입력란을 만들었다. `contact_sheet.jpg`와 개별 원해상도 오버레이로 검토할 수 있다. 원본은 바꾸지 않았다.

| 자료 | 왼쪽만 검출 | 오른쪽만 검출 | 양쪽 검출 | 없음 |
|---|---:|---:|---:|---:|
| 연속 361장 | 14 | 0 | 347 | 0 |
| 독립 12장 | 3 | 3 | 1 | 5 |

이는 **검출 분포**다. 양쪽 실제 차선 중 한쪽을 놓친 프레임도 단일 검출에 포함되므로 실제로 한쪽만 보인다는 라벨로 사용하지 않는다. 실제 단일 관측 14장은 유사한 직선 장면이고, 독립 12장은 시간 연속성을 증명하지 못한다. 실제 좌/우 가림 및 곡선의 연속 검증 자료는 부족하다.

모음 이미지와 sequence_0014/scenes_0006 원해상도 오버레이를 시각 검토했다. sequence에는 노란 도색 주변의 왼쪽 검출, scenes_0004/0006에는 도로 외곽을 따르는 오른쪽 후보, scenes_0006에는 마름모·방향 표시, scenes_0007/0008/0010에는 횡단보도·노면 표시 혼재가 보인다. 이는 정성 관찰이며 검출 곡선의 실제 경계 일치/연석 정답으로 승인하지 않았다. 12장 상태는 OBSERVED_PAIR 1, UNKNOWN 11이고, 실제 가상선 생성 성공 사례는 없다. 14건은 안전하게 생성을 거부한 사례다. 실제 반대 경계와의 가상선 오차는 생성 결과·정답이 없어 UNKNOWN이다. 기존 합성 성공 사례를 실제 성공으로 집계하지 않았다.

## 카메라 설정과 보정 확보 여부

현재 MORAI 컨테이너의 `/opt/morai/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/camera.json`을 읽어 `morai_camera_saved_settings.json`으로 보존했다. 저장 설정에서 확인된 후보는 다음과 같다.

| 항목 | 저장/수신 근거 | 승인 상태 |
|---|---|---|
| 해상도 | 저장 640×480, 실제 영상 동일 | 크기 확인 |
| fx/fy | focalLengthpixel=320 한 값, FOV=90 | fx/fy 독립 검증 안 됨 |
| cx/cy | 저장 principalPoint=(320,240) | active renderer와 재투영 미검증 |
| 왜곡 | 저장 lensDistortion=[0,0,0] | OpenCV D 모델/계수 대응 미검증, 5계수 영벡터로 대체 안 함 |
| 장착 위치 | 저장/TF (1.85,0,.98)m | base_link 상대 위치; 실제 노면 높이 아님 |
| 자세 | 저장/TF roll=0, pitch≈8.55°, yaw=0 | camera body 자세; optical 축 변환 미검증 |
| optical→base | optical 후보 프레임 두 개 모두 없음 | 미확보 |
| CameraInfo | 5초간 149개, K/R/P·크기·stamp=0, D 비어 있음 | 사용 불가 |
| 영상 시각 TF | Camera-1 body TF를 마지막 영상 시각에 조회 성공 | body TF 조회 가능만 확인; optical 및 실제 취득 동기 오차 미검증 |

새 `live_calibration/evidence.json`에 원시 수신·TF 근거를 남겼다. CameraInfo 시각은 0이므로 영상과의 대응을 확인할 수 없다. 검증된 intrinsic/extrinsic/노면 제어점 artifact를 확보하지 못했으므로 운영 BEV 보정을 변경하지 않았다. **BEV 거리 측정 오차는 측정 불가/UNKNOWN**이며, 0m 오차로 표기하지 않는다. 저장 설정이 있다는 이유로 미터 출력 승인을 하지 않는다.

## 좌표 정합 구현 및 제한

신규 `lane_path_alignment.py`와 `lane_path_alignment_node.py`는 진단 전용이다. 명시적으로 `lane_path_alignment_diagnostics`를 실행할 때만 `/perception/lane_geometry`, `/planning/local_path`, TF를 읽고 `/perception/lane_path_alignment` String(JSON)을 발행한다. 기존 launch/주행 프로세스에 자동 연결하지 않았다.

1. 입력 fresh/영상 시각과 GroundBEV 검증 artifact hash가 일치해야 한다. 보정되지 않은 pixel center를 미터로 환산하지 않는다.
2. OBSERVED_PAIR는 양쪽 현재 관측 및 ELIGIBLE 후보가 필요하다. 왜곡 보정 후 ray/노면 교차로 양쪽 base_link 경계를 재계산하고 공통 노면 forward 지지의 중간을 사용한다. 이미지 중점을 노면 중점으로 가정하지 않는다. INFERRED_PAIR는 명시된 가상 중심 픽셀을 검증된 보정으로 투영한다.
3. image stamp의 optical→base TF와 artifact 외부 파라미터가 수치적으로 일치해야 한다. 같은 시각의 map←base_link TF를 조회하며 latest TF로 대체하지 않는다. TF 부재/불일치 시 UNKNOWN이다.
4. local_path는 map 프레임과 양의 최신 stamp가 필요하다. 현재/영상/패스 간 최대 .5초를 기본값으로 검사한다. 혼합 pose frame, 잘못된 수치, 퇴화 곡선을 거부한다.
5. map XY에서 각 차선 중심점의 가장 가까운 **선분 투영점**과 원래 segment index/fraction을 구한다. 중복 패스 점은 제외한다. 진행 접선 왼쪽이 양의 횡오프셋이고, 차선 heading−패스 heading을 [-π,π]로 감싼다. lane center map XYZ, nearest path XYZ, offset, heading 차이, XY 최단 거리, 영상/패스/TF 시각과 calibration hash를 출력한다.
6. 영상이 만료되거나 시계가 역행하면 heartbeat가 숫자를 제거하고 UNKNOWN을 발행한다. 보정이 없으면 map 좌표/오프셋 배열은 비어 있다. 차량 명령/경로 발행자는 없다.

`status=VALID`는 계산용 기하/시각 조건 통과를 뜻한다. 실제 차선 의미와 패스 연관성 승인이 아니다(`semantic_verified=false`, `association_verified=false`, `actuation_enabled=false`). 교차로·평행 도로에서 최단 선분이 원하는 차로일 보장은 없다. 노면 경사와 실제 도로 평면의 변화도 아직 검증되지 않았다.

신뢰도는 확률 대신 검증된 보정+시각 TF의 근거 문자열로 출력한다. 픽셀 재투영 오차를 함께 기록하되 미터 오차로 오인하지 않는다. 보정·TF·Localization·패스의 검증된 오차 예산이 없으므로 `error_estimate_m=null`과 사유를 출력한다. 미터 오차 추정을 임의 생성하지 않는다.

실제 정합 결과는 미보정으로 UNKNOWN이다. 합성 카메라에서 픽셀→노면→base→회전/이동된 map→패스 투영, 좌우 부호와 반대 진행 방향을 검증했으나 실제 MORAI 정확도 수치는 아니다.

## 실시간·테스트·빌드

격리된 `/validation/*` 진단으로 10.019초 측정했다. 영상 297개, 29.64장/초, callback 중앙값 21.26ms/p95 25.38ms다. JPEG debug와 원형 비교는 껐으며 디코딩+현 파이프라인 callback을 포함한다. 정합 453개는 고유 영상 수가 아닌 heartbeat 포함 메시지 수다: NO_FRESH_IMAGE 1, NO_MATCHING_VERIFIED_CALIBRATION 452, 모두 UNKNOWN 및 미터 출력 차단. 기존 노드를 재시작하지 않았으며 이번 검증 노드만 종료했다. **보정 후 정합 계산을 포함한 처리율은 아직 측정하지 못했다.**

기존 저장 replay의 debug 중앙값/p95 24.84/26.49ms는 참고 수치이며 이번 실시간 조건과 다르다. 비교 수치로 성능 향상을 주장하지 않는다.

최종 회귀·좌표 정합 테스트 **108 passed**, perception colcon build **1 package finished**, `git diff --check` 통과. 결과는 별도 `local_data/lane_real_alignment` build/install/log에 보존한다. 신규 테스트는 선분 투영, 중복 패스 점, 반대 진행 방향, 회전/이동, 미보정 차단, 전체 합성 좌표 체인, 영상 시각 TF 조회, stale/프레임/패스 시각/보정 hash/TF 실패와 cache 만료를 확인한다. 빌드의 기존 control/planning/morai 의존 패키지는 기존 install에서 읽었다.

재현(컨테이너에서 ROS 및 기존 install setup source, PYTHONPATH에 perception 소스 추가):

```bash
python3 /workspace/tools/perception/audit_lane_real.py --sequence /workspace/local_data/lane_reference_stage4/release_sequence/frames.jsonl --scenes /workspace/local_data/lane_reference_stage4/release_scenes/frames.jsonl --output <새 출력 경로>
python3 /workspace/tools/perception/probe_lane_calibration.py --seconds 5 --output <새 출력 경로>
python3 /workspace/tools/perception/validate_lane_alignment_live.py --seconds 10 --output <새 출력 경로>
```

## 다음 차선 변경 개발 전에 필요한 근거

- active MORAI projection/왜곡 모델과 fx/fy/cx/cy 확보, camera body/optical 축 검증, optical TF 및 영상 취득 시각 대응 확인.
- 독립적인 영상/노면 제어점과 실제 장착 높이·노면 평면 검증, 거리별 홀드아웃 미터 오차 및 최대 사용 거리 설정.
- 실제 좌/우 단독 가림, 곡선, 노면 문자/연석 혼재의 연속 기록과 독립 좌/우 경계 polyline 라벨. 먼저 실제 기준선 의미와 가상선 반대 경계 오차를 평가.
- 영상 시각 TF와 stamped local_path의 동시 기록, localization/시간/노면/검출 오차 전파 예산, 교차로 패스 연관성 검증 및 보정 후 실시간 처리 측정.
- 위 근거가 확보된 후 별도 단계에서 차선 변경 정책·차량 실행 검증. 현재 진단 수치를 주행 허가로 사용하지 않는다.
