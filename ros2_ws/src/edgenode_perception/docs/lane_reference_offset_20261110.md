# OpenCV 4단계 — 기준선·폭 이력·법선 가상 경계

2026-11-10. 현재 planning에서 실제 코드 수정·테스트·빌드·비교를 완료했다. 추가 브랜치·커밋·GitHub 푸시는 하지 않았다. 호스트 /home/han/EdgeNode/ros2_ws는 컨테이너 /workspace/ros2_ws다.

**기준선과 가상 경계 모듈을 구현했다. 관측과 추정은 별도 출력이다. 실제 기록에서 14회는 가상 생성을 차단했으며 실제 선택 오류 감소는 입증되지 않았다.** 합성 직선·곡선·가림에서는 생성과 급변/만료 차단을 확인했다. 실제 BEV는 UNCALIBRATED이고 미터 추정은 전부 차단됐다.

## 1. 기준선 선택

신규 lane_reference.py는 현재 관측된 좌/우 경계만 기준선 후보로 사용한다. 기존 lane_tracker 후보/선택과 EDLines 비교 근거를 읽으며 관측되지 않은 선분·가상 경계·과거 경계를 기준선으로 승격하지 않는다.

관측 길이는 영상 높이 8% 이상, 개별 도색 ridge score는 0.35 이상, 정상 EDLines backend의 위치·방향 일치와 chain score 0.2 이상 및 공통 지지 35% 이상이 필요하다. 곡률·방향의 급격한 불일치, 충분히 지지되는 폐곡선 표시와 연석 의심+EDLines 불일치도 검사한다. 이전 프레임과 공통 지지에서 위치/방향이 일관된 관측 2개가 있어야 확정한다. 최고 전체 confidence를 단순 선택하지 않는다.

선택 점수는 도색/ED 근거·관측 길이·표시 중첩을 함께 사용하며 현재 기준선이 계속 유효하면 점수 차이가 20% 미만일 때 유지한다. 문자/화살표 의심은 기본적으로 감점이고 모든 후보를 제거하는 조건이 아니다. 근거가 부족하거나 현재 관측이 없으면 UNKNOWN으로 기록한다. paint score, ED chain ID·score, RMS 거리·방향 차이, 곡률, 연속 hits, 의심 근거와 통과한 조건을 함께 남긴다. 이 값은 교정된 확률이 아니다.

실제 4번·6번은 전체 점수가 높을 수 있어도 EDLines 위치 불일치와 외곽/기울기 근거로 기준선 UNKNOWN이다. 기존 raw 선택을 삭제한 것이 아니며 이 경계가 확정적으로 연석이라는 주장도 아니다.

## 2. 차선폭 추정·갱신·만료

현재 양쪽 경계가 관측되고 기존 폭 기하 검증과 양쪽의 다중 근거 조건을 만족한 경우에만 폭 이력을 갱신한다. 기본 픽셀 폭·단일 경계의 기존 inferred center·가상 경계로부터 폭을 학습하지 않는다. 초기 2프레임 확인 전에는 저장하지 않는다.

- 유효 BEV: 현재 관측 지면 경계의 중심선 법선 교점 거리 profile을 미터로 저장한다. 검증된 평면/프레임과 실제 관측 지지 안에서만 계산한다.
- 미보정: 픽셀 좌표를 (s,t)=(-image_y,-image_x)로 직교 재표현한 상대 평면에서 같은 유클리드 법선 거리를 사용한다. 단위는 PIXELS_RELATIVE이며 BEV나 실제 도로 폭이 아니다. 이 좌표 재표현은 거리 보존 변환일 뿐 교정이 아니다.
- profile 변화가 15%를 넘으면 이전 폭을 덮어쓰지 않고 HELD_CHANGE로 둔다. 보류 중 가상 생성도 차단한다. 새 폭이 3개 연속 양쪽 관측에서 안정적으로 확인되어야 채택한다. 중간 단일 관측/소실은 연속 확인 횟수를 끊는다.
- 기존 기하 검증이 폭 급변을 TEMPORALLY_UNCONFIRMED/불일치로 판정한 경우에도 이전 폭으로 추정하지 않도록 보류한다. 기준선 이동으로 시간적 확인이 깨진 경우도 폭 변화 검사를 우회하지 않는다.
- 최대 나이는 12 처리 프레임 또는 0.6초다. 둘 중 하나라도 넘으면 EXPIRED로 폐기한다. 같은 기본 폭으로 대체하지 않는다. Source timestamp, clock 종류, source frame, age, 상대 신뢰도·출처·profile·갱신/보류 사유를 기록한다.
- ROS에서는 원본 영상 stamp를 사용한다. 오프라인에서 stamp를 주지 않으면 monotonic 처리 시각과 프레임 나이를 함께 쓴다. 시각 역행, 영상 크기/프레임/보정·단위 context 변경, stale 입력에서는 상태를 초기화한다. 보정 상실 시 미터 폭을 픽셀 폭으로 재사용하지 않는다.

## 3. 법선 오프셋과 상태/API

가상선은 현재 기준선의 국소 접선으로부터 계산한 법선 방향으로 폭 profile만큼 이동시킨다. 직선과 곡선 모두 지원하며 곡선에서 단순 X축 이동을 하지 않는다. 접선에 수직인 오프셋, 유한 곡률/폭 조건, 접힘 방지와 현재 ROI 유효성을 검사한다.

폭을 배울 때 기준선의 법선 오프셋이 실제 반대쪽 관측 polyline을 재현하는지도 확인한다. 정규화된 재현 차이가 15% 이하여야 해당 side를 가상 생성에 허용한다. 이는 특히 미보정 영상에서 중요하다. 영상의 원근으로 두 경계가 크게 벌어지면 상대 폭을 측정할 수 있어도 그 폭으로 기준선을 법선 이동한 결과가 반대 경계를 나타내지 않을 수 있다. 이를 기본 폭이나 X축 이동으로 우회하지 않는다.

생성 anchor는 현재 기준선 지지와 폭 profile의 관측 지지의 교집합이다. 현재 기준선이 폭을 배운 당시와 크게 달라져도 차단한다. 영상/ROI/BEV 유효 영역 밖의 샘플은 제거하고 연속 유효 구간만 사용한다. 너무 짧거나 접히는 오프셋은 차단한다. 과거 기준선을 연장하지 않는다. 가상선은 status=INFERRED, observed=false, 제한 근거와 source width frame을 갖는다.

새 결과는 기존 JSON의 lane_reference 아래에 추가한다:

| state | 의미 | 중심 출력 |
|---|---|---|
| OBSERVED_PAIR | 현재 두 경계와 페어 기하가 관측됨 | observed_centerline_px |
| SINGLE_REFERENCE | 현재 한 기준선을 신뢰할 수 있지만 가상 생성이 차단됨 | 새 추정 중심 없음 |
| INFERRED_PAIR | 현재 기준선+유효 관측 폭으로 가상선 생성 | inferred_centerline_px, 유효 보정 때만 inferred_centerline_base_m |
| UNKNOWN | 현재 관측·시간·다중 근거 부족 | 새 중심 없음 |

동시에 양쪽이 관측되면 실제 관측 중심을 사용하고 가상선으로 대체하지 않는다. 두 raw 경계가 있어도 기하 검증이 미확정이면 새 상태는 단일 기준선/UNKNOWN일 수 있으며 원본 관측은 그대로 남는다.

**기존 left/right, detection_mode, center_x_px, confidence, centerline_px 등의 의미와 ROS 토픽을 보존했다.** 가상선을 기존 left/right에 넣지 않고 기존 전체 confidence/오차를 추정 중심으로 덮어쓰지 않는다. 기존 SINGLE_INFERRED_CENTER와 그 중심 값은 이전 알고리즘의 추정으로 남으며 새 소비자는 lane_reference의 명시적 source/state를 읽어야 한다. 이번 작업에서 차량 제어 소비자를 추가하지 않았다.

## 4. EDLines 및 반복 계산 최적화

실제 OpenCV EDLines를 유지했다. ROI 바운딩 박스와 약 6 검출 픽셀의 gradient context만 native detectEdges/detectLines에 입력하고 결과 좌표를 원래 영상으로 복원한다. 최종 선분은 엄격하게 현재 ROI·영상 안으로 제한한다. 프레임 밖 복원 좌표를 허용하지 않는다. 완전히 ROI 내부 픽셀만 쓰면 경계 gradient를 바꿀 수 있어 작은 halo를 명시적으로 유지했다.

실제 640×480 구간에서 native 검출 픽셀은 전체의 약 27.7%였다. 선분 예산 128, NFA, 최소 길이, 방향·중첩·도색 대비·곡률·형태 검사 조건을 유지했다. 최소 길이는 crop 폭이 아닌 원래 영상 scale에 맞춘다. 선분 쌍의 사전 검사를 배열 연산으로 묶고 9개 sample 반복을 줄였다.

새 폭 추정의 25개 법선 교점도 배열화했다. 3단계 알고리즘과 샘플 수·교점/지지 검사 조건이 같으며 기울어진 선과 곡선에서 1e-10 허용 오차로 일치를 확인했다. 속도를 위해 기하 검증을 생략하지 않았다. ROI crop 때문에 native edge 분할/NFA 문맥은 달라질 수 있으므로 실제 기록 회귀를 별도로 확인했다.

## 5. 실제 361프레임·12장 비교

보존한 3단계 소스와 동일 bytes/SHA-256의 영상을 독립 상태로 비교했다. 12장은 독립 장면이므로 매 이미지에서 reset하고 시간적 지표를 계산하지 않았다. 따라서 한 장만으로는 2프레임 기준선 확인을 통과시키지 않았다.

| 데이터·버전 | 왼쪽/오른쪽 | 양쪽 관측 | pipeline 중앙값 ms | debug 중앙값/p95 ms | EDLines 중앙값 ms |
|---|---:|---:|---:|---:|---:|
| 361프레임 · 3단계 | 361/347 | 347 | 24.18 | 25.77/27.59 | 9.97 |
| 361프레임 · 4단계 | 361/347 | 347 | 23.17 | 24.84/26.49 | 8.06 |
| 12장 · 3단계 | 4/4 | 1 | 21.90 | 23.95/58.04 | 10.99 |
| 12장 · 4단계 | 4/4 | 1 | 20.62 | 22.29/28.89 | 9.06 |

기존 성공 페어 손실 0개. 373개 입력의 detection_mode·center_x_px·confidence가 이전과 동일하다. 연속 위치 변화 중앙값/p95도 동일하다: 왼쪽 0.010/0.038px, 오른쪽 0.087/0.957px. 따라서 기존 raw 선택 오류가 감소했다거나 위치 정확도가 향상됐다고 주장하지 않는다.

연속 영상의 새 상태는 OBSERVED_PAIR 347개, SINGLE_REFERENCE 14개다. 기준선은 첫 프레임 확인 전 NONE 1개, 이후 left 360개다. 상대 폭은 첫 프레임 미확정 후 VALID 360개였지만, 픽셀 법선 오프셋의 반대 경계 재현 조건을 만족하지 않아 14개 단일 기준선 프레임의 가상 생성을 차단했다. **실제 영상에 가상 경계를 생성했다고 보고하지 않는다.**

12장의 새 상태는 OBSERVED_PAIR 1개와 UNKNOWN 11개다. 시간 확인 자료가 없으므로 기준선/폭을 임의 확정하지 않았다. 4번·6번은 EDLines 위치 불일치와 외곽 기울기 근거가 기준선 UNKNOWN에 반영된다. 6번의 ED chain score 자체가 높아도 위치 RMS 약 93.9px로 일치하지 않아 기준선으로 쓰지 않았다. 8번도 낮은 도색/ED 지지와 방향 불일치를 기록했다. 각 사유는 case_review.json에 남겼다. 라벨이 없어 실제 연석 정답·정확도 감소율은 알 수 없다.

시간은 같은 컨테이너(Python 3.10.12/OpenCV 4.5.4)의 순차 replay wall-time이다. pipeline은 렌더링 전, debug는 모자이크까지이며 JPEG 디코딩/인코딩과 ROS는 제외한다. 같은 실행에서 EDLines 비용은 약 19% 감소했으나 새 기준선/폭 관리 비용이 생겨 전체 감소는 작다. 과거 별도 실행의 24.83ms와 현재를 직접 비교해 큰 속도 향상을 주장하지 않는다. 12장 p95에는 초기화·고정 실행 순서 영향이 크다.

## 6. 합성 직선·곡선·가림·만료 비교

동일한 생성 영상 94프레임을 이전/현재 검출기에 실행했다. 양쪽·왼쪽만·오른쪽만·완전 소실·부분 가림·120→180 상대 픽셀 폭 변화·장기 단일 관측·한쪽만 밝은 노면을 포함한다. 생성된 직선/곡선의 latent 반대 경계를 알고 있어 상대 픽셀 기하 차이를 별도로 계산했다. 이 정답은 합성 fixture에만 적용하며 실제 MORAI 정확도 자료가 아니다.

| 합성 종류/구간 | 새 상태 | 추정 프레임 | 가상선-생성 경계 거리 중앙값(px) |
|---|---|---:|---:|
| curve/blank | UNKNOWN:2 | 0 | — |
| curve/both | OBSERVED_PAIR:13 | 0 | — |
| curve/left | INFERRED_PAIR:17, SINGLE_REFERENCE:4 | 17 | 0.033 |
| curve/partial_left | INFERRED_PAIR:3 | 3 | 0.029 |
| curve/pavement | UNKNOWN:3 | 0 | — |
| curve/right | UNKNOWN:1, INFERRED_PAIR:4 | 4 | 0.039 |
| straight/blank | UNKNOWN:2 | 0 | — |
| straight/both | OBSERVED_PAIR:13 | 0 | — |
| straight/left | INFERRED_PAIR:17, SINGLE_REFERENCE:4 | 17 | 0.000 |
| straight/partial_left | INFERRED_PAIR:3 | 3 | 0.000 |
| straight/pavement | UNKNOWN:3 | 0 | — |
| straight/right | UNKNOWN:1, INFERRED_PAIR:4 | 4 | 0.000 |

총 48프레임에서 INFERRED_PAIR를 생성했다. 오른쪽만 보이는 첫 프레임은 시간 확인 부족으로 UNKNOWN이며 이후 생성한다. 3개 연속 새 관측 확인 전에는 급변 폭을 보류하고, 오래된 폭이 만료되면 SINGLE_REFERENCE로 바뀌며 가상/추정 중심이 사라진다. 실제 관측이 없으면 폭이 아직 유효하더라도 UNKNOWN이며 과거 기준선은 출력하지 않는다.

합성 곡선은 단순 X축 이동으로 만들지 않고 알려진 기준 곡선의 법선으로 반대 경계를 생성했다. 상대 거리 결과는 해당 생성 모델의 수치적 일관성일 뿐 실제 영상의 위치 오차 개선이나 미터 정확도가 아니다. 실제 연석 높이/도로 의미·ego 이동·다른 곡률·카메라 자세·노면 경사에 대한 승인 자료도 아니다.

## 7. 시각화·실시간·테스트·빌드

관측은 실선, 기준선은 흰색 강조 실선, 가상선은 주황 점선, 관측 중심은 녹색, 추정 중심은 자홍 점선으로 구분한다. 폭 수치·단위·VALID/HELD_CHANGE/EXPIRED·source pair age와 기준선 paint/ED score·연속 hits를 표시한다. 미선택이면 UNKNOWN 사유를 보여준다. synthetic preview에는 합성임을 표시했다.

실제 MORAI 10초 진단에서 기준/현재/BEV 디버그를 각각 173/173/173개 받았다. geometry 269개 모두 FRESH이며 새 상태는 {'OBSERVED_PAIR': 257, 'SINGLE_REFERENCE': 12}였다. heartbeat 수는 고유 영상 수가 아니다. 가상 경계는 0개이고 실제 미터 결과 및 추정 미터 좌표 차단을 확인했다. BEV는 UNCALIBRATED, callback 중앙값은 53.24ms다. 비교용 원형 검출기·JPEG·3개 출력이 포함되어 30Hz 모든 프레임 처리를 보장하지 않는다. 진단 노드는 종료했고 운영 노드는 재시작하지 않았다.

pytest **117 passed**: 기존 90개 + 신규 27개. 실제 native EDLines 전체 파이프라인의 좌/우 가림·관측 API 분리, 곡선 법선·급변 확인·폭 frame/time 만료·연석 의심/높은 confidence·부분 지지·시계 역행·기준선 위치 변경·ROI/해상도 복원·보정 상실·유효 합성 미터 좌표·ROS stale 무효화를 포함한다. 새 native ROI 모드와 배열 교점의 동등성도 검사했다.

유효 합성 카메라에서는 관측 3m 법선 폭으로 미터 가상 경계를 만드는 테스트를 통과했다. SYNTHETIC_TEST 허용은 테스트 인스턴스에만 명시적으로 주며 운영 보정 생성자가 이를 거부하는 기존 규칙을 유지한다. 임의 MORAI 보정값은 추가하지 않았다.

perception colcon build 성공(1 package finished). 기존 install의 의존 패키지를 사용하며 build/install/log는 local_data/lane_reference_stage4 아래로 분리했다. Localization·Planning·Control·APF 및 /ctrl_cmd 구조를 변경하거나 차선 결과를 제어에 연결하지 않았다. 기존 결과/변경 금지 소스 358개의 해시와 기존 HEAD·planning 유지도 확인했다.

## 8. 수정 파일·출력·재현

- 신규 핵심: edgenode_perception/lane_reference.py.
- 수정 핵심: lane_pipeline.py(추가 진단 namespace), lane_edlines.py(ROI/배열 최적화), lane_visualization.py(기준선/추정 표시), lane_detection_node.py(영상 stamp 전달/stale 결과 초기화).
- 설정: config/lane_detection.kcity.yaml. lane_reference_enabled/edlines_roi_only=true인 개발 프로필, enabled=false 유지. 기본 API KCITY의 새 플래그는 false다.
- 신규 테스트: test/test_lane_reference_stage4.py, test/test_lane_reference_node.py.
- 도구: evaluate_lane_stability.py의 --stage4, 신규 evaluate_lane_reference.py, validate_lane_live.py의 새 상태 집계.
- 보존: lane_tracker.py, lane_mask_legacy.py, lane_mask_color.py, lane_roi.py, lane_bev.py, lane_geometry_validation.py는 3단계와 바이트 단위 동일.

새 진단 구조: lane_reference.state/reference/reference_candidates/width/virtual_boundary/observed_centerline_px/inferred_centerline_px/inferred_centerline_base_m/center_source. 관측/추정 리스트는 서로 대체하지 않는다. actuation_enabled=false, semantic_verified=false, confidence_is_probability=false다.

산출물:

- local_data/lane_reference_stage4/release_sequence/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}
- local_data/lane_reference_stage4/release_scenes/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}
- local_data/lane_reference_stage4/release_synthetic/{summary.json,frames.jsonl,*.jpg}
- local_data/lane_reference_stage4/previews/{left_occlusion,right_occlusion,curve_observed,curve_occlusion,width_held,width_expired,unknown_blank,case_04,case_06}.jpg
- local_data/lane_reference_stage4/case_review.json
- local_data/lane_reference_stage4/live_debug/{summary.json,reports.jsonl,improved_*.jpg,bev_*.jpg,node.log}
- local_data/lane_reference_stage4/{tests.log,build.log,preservation_hashes.json,initial_head.txt}, stage3_snapshot/edgenode_perception/.

컨테이너에서 ROS와 기존 install setup을 source하고 PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:$PYTHONPATH를 설정한다. 실제 replay는 evaluate_lane_stability.py --stage4 --baseline /workspace/local_data/lane_reference_stage4/stage3_snapshot --manifest <기존 manifest> --output <새 경로>를 사용한다. 독립 12장은 --independent-images를 추가한다. 합성 비교는 evaluate_lane_reference.py에 같은 baseline과 새 output을 준다. 원본 1·2·3단계 산출물은 덮어쓰지 않았다.

다음 실측 검증에는 실제 보정·광학/노면 좌표 검증과 차선/연석/표시의 정답 라벨, ego 이동·커브·가림 자료가 필요하다. 현재 미보정 상대 추정이나 합성 결과를 실제 주행 경계로 승인하지 않았다. 기존 로컬 패스와의 미터 차이 계산도 추가하지 않았다.
