# K-City 노란 차선 개선 및 검증 — 2026-11-10

수정 전 파일은 `local_data/lane_validation/yellow_review/baseline/edgenode_perception/`에 보존했다. 기존 실행 중인 `/tmp/edgenode-lane-shadow-install` 설치본은 교체하거나 재시작하지 않았다. 개선본은 소스 경로를 사용하는 별도 `lane_validation_node`에서 출력 토픽을 `/perception/lane_validation/`으로 remap하여 실행했다. SHADOW_ONLY, actuation_enabled=false 유지. perception_node.py 변경 없음. YOLO·LiDAR·APF·제어 구현 변경 없음. MORAI와 운영 노드 재시작 없음.

## 미검출 원인

현재 수집 첫 프레임에서 기존 오른쪽 단측 결과(confidence 0.306, support 281–320)가 사용자 보고와 재현된다. 원본 이미지 640×480에서 K-City ROI는 y=206–345, 요청 lookahead=259다. 기존 C-Track ROI y=264–470은 후드 영역을 크게 포함하므로 K-City에 부적합하다. 이번에는 K-City ROI를 변경하지 않았다. K-City ROI도 하단에 후드·도로 경계가 걸쳐 있어 후보 필터가 필요하다.

기존 마스크는 gray → CLAHE(2.0) → Gaussian(3) → 밝기>=160 또는 밝은 영역 인접 Sobel>=40 → close(3) → ROI다. 노란색에 독립적인 색상 경로는 없었다. 하지만 이번 장면의 직접 원인은 마스크 누락보다 후보 필터였다.

첫 프레임 HSV 노란 픽셀 2,733개 중 기존 마스크 누락은 27개(약 0.99%)다. 안쪽 황색 후보(base x=179,y=287)는 노란 샘플 비율 1.0, 양측 대비 중앙값 46, 대비>45 통과율 0.56이라 요구치 0.60에서 탈락했다. 바깥 황색 후보(x=18,y=329)는 노란 비율 0.975, 대비 중앙값 44, 통과율 0.35로 탈락했다. 마스크만 보완하고 대비를 45로 유지한 초기 ablation은 현재 37장 모두 기존 단측 결과였다. 최종 비교의 `mask_only` 프로필은 기하 보완도 포함하므로 순수 마스크 ablation으로 해석하지 않는다.

## 알고리즘·설정

| 항목 | 기존 K-City | 개선 K-City |
|---|---|---|
| ROI / lookahead | .43–.72 / .54 | 동일 |
| 흰색 밝기/Sobel/CLAHE/morph | 160 / 40 / 2 / 3 | 동일 |
| 노란색 마스크 | 없음 | OpenCV HSV H=15–40, S>=75, V>=70, ROI 내 OR 결합 |
| 흰색 후보 양측 대비 | >45 샘플 비율>=.60 | 동일 |
| 노란 후보 양측 대비 | 흰색과 동일 | HSV 샘플 비율>=.60인 후보에만 >20 샘플 비율>=.60 |
| 원근 쌍 | 공통 구간 전체 최소 폭 미달 시 거부 | 소실점 쪽 좁은 구간을 제외하고 유효 분리 구간 평가 |
| 이중 황색선 | 바깥 선 선택 가능 | 안쪽 황색 후보를 건너뛴 쌍 거부, 단측 바깥 후보 순위 감점 |
| 확정 여부 | 별도 필드 없음 | PAIR이며 confidence>=.60일 때만 CONFIRMED_PIXEL_PAIR, 나머지 UNKNOWN |

기존 row-run 추적, robust 2차 fit, 두께·픽셀·양측 대비·공통 support·폭·곡률·temporal ranking·jump penalty·width EMA·age expiry를 유지했다. 노란색 영역도 밝은 ridge와 두께 조건을 통과해야 한다. 색만으로 도로 경계나 차로 용도를 확정하지 않는다. bus_lane_status, marking_type, lane_change_permission은 UNKNOWN이다. 흰색 마스크는 기존 구현을 그대로 호출한다.

관측된 fit만 left/right observed=true로 내보낸다. 한쪽일 때 반대 경계와 관측 centerline을 만들지 않는다. `observed_center_x_px`, `inferred_center_x_px`, `center_source`, `lane_status`를 추가했다. 하위 호환용 기존 center_x_px/lane_error는 계속 추정값일 수 있으므로 반드시 상태를 함께 읽어야 한다. 픽셀 쌍 확정은 실제 도로 경계나 운행 가능성 인증이 아니다.

mask_diagnostics, candidate_decisions, rejected_candidates, pair_decisions에 마스크 픽셀수, 샘플 부족·support·두께·대비·픽셀수·예산 거부, 쌍 기하 거부, 최종 선택/순위 미선택을 기록한다. 디버그 영상에는 실제 support, 후보 채택/거부, 추정 중앙 표시, UNKNOWN 상태가 표시된다.

## 동일 저장 영상 비교

`recorded_compare_01/frames.jsonl`의 동일 경로 138개를 직접 사용했다. 138개 해시가 모두 고유하다. 디렉터리 경계에서 추적기를 reset했다. 원본과 개선본 각각 독립적인 시간 상태를 사용했다.

| 자료 / 출력 | 기존 | 개선 |
|---|---:|---:|
| 저장 138장 PAIR | 94 | 99 |
| 저장 138장 SINGLE | 44 | 39 |
| 저장 138장 좌측 관측 | 130 | 138 |
| 저장 138장 우측 관측 | 102 | 99 |
| 저장 138장 confidence 중앙값 | .4593 | .5841 |
| 현재 수집 동일 37장 PAIR | 0 | 19 |
| 현재 수집 동일 37장 SINGLE | 37 | 18 |
| 현재 수집 동일 37장 좌측 관측 | 0 | 37 |
| 현재 수집 동일 37장 우측 관측 | 37 | 19 |

이 수치는 출력 빈도이지 정확도가 아니다. 라벨이 없어 accuracy/precision/recall, 실제 중심 오차, FP/FN 개수는 산출하지 않았다. 기존 우측 37개는 짧은 하단 후보였고, 개선 후 일부 프레임에서는 그것과 잘못된 바깥 황색선을 묶는 대신 단측 UNKNOWN을 선택한다. 단순 관측 개수 증감을 개선/퇴행의 정확도 근거로 사용하면 안 된다.

## 실시간 검증

최종 `live_release_runtime`: 독립 SHADOW 8초, raw=201/valid=201, observer=201. 상태 메시지 279개 중 fresh=266, stale=13. 기록된 fresh 고유 source stamp는 200개(관측 노드 종료 시점 때문에 처리 수와 차이). 좌측 관측 200, 우측 관측 72, PAIR=72, SINGLE=128. CONFIRMED_PIXEL_PAIR=19, UNKNOWN=181. confidence 중앙값=.5011. stale의 발생 원인은 이번 짧은 검증에서 분리 규명하지 못했다. stale 시 기존 노드 로직대로 geometry를 비우고 confidence=0, UNKNOWN 출력한다. 장시간 동작이나 다양한 주행 구간 안정성을 검증한 것은 아니다.

## 오인식 사례 및 남은 문제

- 초기 개선본이 이중 황색선 바깥 선과 우측 하단 짧은 후보를 묶었다. 증거: `live_replay/0000_after.jpg`. 안쪽 황색선 중간 후보 거부를 추가한 최종 `live_release/0000_after.jpg`에서는 안쪽 황색선과 우측 흰색선이 선택된다.
- 원본 장면 오른쪽은 사선 해칭과 연결된 경계다. 카메라만으로 일반 차선/노견/해칭 경계의 법적 의미는 확정할 수 없다. road_boundary_verified=false 유지.
- 우측 흰색의 양측 대비·연속 support 부족으로 현재 동일 37장 중 18장은 단측이다. 흰색 필터를 일괄 완화하지 않았다. 좌우 안정 검출 목표는 부분 달성이며 완료된 것으로 주장하지 않는다.
- 안쪽 황색선이 가려지거나 탈락하면 바깥 황색선 방지 규칙도 근거가 부족해질 수 있다. 색만으로 황색선을 항상 왼쪽으로 해석하는 기존 문맥 추정 역시 다른 도로 배치에서는 틀릴 수 있다.
- HSV·노란 대비 임계값은 이번 조명에 대한 임시값이다. 그림자·야간·교차로·특수 표시·버스전용차선 구별 검증은 부족하다. UNKNOWN 유지.
- 138장은 정적인 제한된 장면이다. 수동 라벨과 다른 주행 구간을 확보해야 정량적인 오검출·미검출 검증이 가능하다.

## 수정 파일·재현

- edgenode_perception/lane_mask_color.py (신규)
- edgenode_perception/lane_pipeline.py
- edgenode_perception/lane_tracker.py
- config/lane_detection.kcity.yaml
- test/test_lane_yellow.py (신규)
- tools/perception/compare_lane_yellow.py (신규)
- 이 보고서

차선 legacy/ROS/color 테스트 합계 34 passed. Python 구문 검사 통과. perception_node.py git diff 없음. 검증용 영상·JSON·baseline은 `local_data/lane_validation/yellow_review/`에 있다. 재현 시 컨테이너에서 ROS 환경을 source하고 소스 경로를 기존 PYTHONPATH 앞에 추가한다. `compare_lane_yellow.py --manifest .../recorded_compare_01/frames.jsonl --baseline .../yellow_review/baseline --output <새 경로>`로 재생한다. live는 기존 `check_lane_shadow.py`를 사용하며 출력은 remap된다. 운영 설치본 적용은 수행하지 않았다.
