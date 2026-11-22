# K-City 우측 차선·최신성 안정화 검증 — 2026-11-10

직전 황색선 개선본을 baseline으로 보존하고 개선했다. 운영 중인 차선 설치본은 교체하지 않았다. 모든 실시간 검증은 별도 lane_validation_node와 /perception/lane_validation/* remap에서 수행했다. SHADOW_ONLY, actuation_enabled=false 유지. MORAI·운영 노드 재시작, 제어 연결, YOLO·LiDAR·Planning·Control·APF 자체 수정은 하지 않았다. 기존 작업 트리에 있던 다른 기능 변경은 그대로 보존했다.

검출 빈도와 정확도는 구분한다. 이번 개선으로 우측 관측의 끊김은 줄었지만 실제 도로 차선의 의미·인접 차선 식별·일반 주행 안정화는 완료되지 않았다.

## 원인: 마스크 / 후보 형성 / 필터 / 쌍 선택

이전 현재 영상 camera_0028.bin의 흰색 후보(base=465,y=287)는 기존 마스크와 row-run 추적에 존재했다. 양측 배경보다 45 이상 밝은 행 비율이 .5833으로 기준 .60에 못 미쳐 후보 필터에서 제거됐다. 대비 중앙값은 51.5였다. 해칭 연결과 밝기 변화 때문에 전체 추적 행의 일부가 밝은 ridge가 아니었다. 마스크 밝기 160을 일괄 낮추거나 도로 텍스처까지 추가할 이유는 없었다.

수동 좌표 12장/각 우측 3점의 단계별 분석:

| 우측 라벨 지점(36개) | 직전 개선본 | 이번 개선본 |
|---|---:|---:|
| 기존 마스크가 라벨 ±3px 부근에 존재 | 36 | 36 |
| 필터 통과 후보가 라벨 ±8px에 존재 | 23 | 29 |
| 최종 우측 경계가 그 높이를 실제 support로 포함 | 18 | 20 |

이는 마스크 전체가 정확하다는 뜻이 아니다. 라벨 지점의 픽셀 존재 검사다. 후보는 존재해도 common support·내측 황색선·기하·쌍 ranking 때문에 최종 선택되지 않을 수 있다. 아래 원본/후보/선택 결과와 rejection 로그로 분리 재현할 수 있다.

- stage_counts: mask_nonzero, raw_row_runs, eligible_row_runs, wide_or_edge_or_thin_runs, raw_tracks.
- rejected_candidates: 필터 단계, 좌표, 행 부족·support·두께·양측 대비·픽셀 부족·예산 거부. 대비 실패에는 fit/support/residual/thickness를 추가.
- candidate_decisions: 필터 통과 후보 fit, quality, yellow_fraction, partial_ridge, 최종 채택 또는 ranking 미선택.
- pair_decisions: 공통 support/분리 폭/교차/안쪽 황색 후보/중앙 bracket/geometry/score별 거부·순위 근거.

ROI .43–.72(640×480에서 y=206–345), lookahead .54(y=259)는 유지했다. 수동 우측 지점이 전부 마스크에 존재하므로 이번 주원인은 ROI 누락이 아니었다. 하단 ROI에는 후드와 도로 가장자리가 포함되며, mask만으로 차선을 결정하지 않는다. 두 경계의 공통 관측 support 안으로 관측 높이를 이동하고 단측 추정과 구분한다. 곡선에서 이미지 중앙 bracket 및 기존 황색 side 가정은 여전히 제한이다.

## 개선 알고리즘과 시간적 안정성

white_partial_ridge_enabled=true를 K-City 프로필에 추가했다. 기본 흰색 mask, gray/Sobel/CLAHE, 원래 대비 45 및 통과율 .60은 그대로다. 다만 통과율이 .50 이상인 비황색 후보에 한하여, 원래 fit residual<=2px/640, 수직 span>=.12H, 두께<=12px/640, 실제 ridge 행>=8이면 양측 대비>45인 행만 남겨 재적합한다. 남은 span>=.10H와 행 coverage>=.45, 기존 픽셀 최소/geometry/ranking 조건을 다시 통과해야 한다. 마스크가 없는 행이나 과거 선을 채워 넣지 않는다. 원래 대비 비율을 confidence 가중치로 유지해 confidence를 1로 재계산하지 않는다. partial_ridge 여부를 출력한다. 설정을 false로 하면 이 추가 경로는 꺼진다. C-Track 기본에서는 비활성이다.

기존 width EMA/age expiry, pair 및 single temporal ranking, jump penalty, 관측 support 제한을 유지했다. 단기 track_id와 association_hits를 추가했다. 같은 side에서 공통 support RMS 거리<=12px/640이며 마지막 관측으로부터 5프레임 이내인 경우에만 ID를 이어준다. 이는 영상 경계 추적 ID이며 지도 lane_id가 아니다. 미검출 프레임에는 저장한 경계를 출력하지 않고 left/right=null이다. 5프레임을 넘으면 association 메모리도 폐기한다. 형상/센서 reset 시 초기화한다.

boundary_evidence_score(개별 후보의 영상 근거), 기존 overall confidence, freshness를 별도로 제공한다. 좌우 관측이 모두 있고 confidence>=.60일 때만 CONFIRMED_PIXEL_PAIR다. 단측과 저신뢰/실패는 lane_status=UNKNOWN이다. 단측 center_source=INFERRED_WIDTH이며 observed_center_x_px=null, 반대 observed 경계와 관측 centerline을 생성하지 않는다. LOST는 유효 영상에서 후보가 없다는 검출 모드이고 semantic 상태는 UNKNOWN이다.

## stale 원인과 수정

직전 live_release_runtime/status.jsonl의 fresh=false 13개를 전부 확인했다. 모두 WAITING_FOR_IMAGE였고 receive_age/source_age/raw_receive_age가 null이었다. 센서 수신 이후 실제 차선 결과가 .5초를 넘겨 stale이 된 증거는 아니며, 시작 대기를 stale로 합산한 보고상의 혼동이었다. 이 기록으로 전송/처리 지연이 전혀 없다고 일반화하지 않는다.

- freshness_status=WAITING/FRESH/INVALID, freshness_reason을 추가했다. 시작 대기, 기존 원본/중복 타임스탬프/해독 오류, CLOCK_ROLLBACK, PROCESSING_TIMEOUT, RECEIVE_TIMEOUT, SOURCE_TIMEOUT을 분리한다.
- ingress_source_age_s와 processing_ms를 별도로 기록한다. receive_age는 처리 완료가 아니라 callback 진입부터 계산하여 긴 처리가 수신 결과 나이를 새것으로 만들지 않게 했다.
- 이미지 subscriber를 BEST_EFFORT KEEP_LAST depth=1로 제한해 밀린 프레임 처리를 줄였다. 이것이 과거 13건의 원인이었다고 주장하지 않는다.
- 만료 시 last_report를 명시적으로 비우고 tracker를 reset한다. 출력 geometry는 null/empty, confidence=0, confidence_valid=false, UNKNOWN이다. 시간이 되돌아와도 만료 결과를 부활시키지 않는다. 새 유효 영상만 결과를 복구한다.
- fresh는 시간 유효성, lane_status와 confidence는 영상 근거다. fresh=true라도 검출 실패/UNKNOWN일 수 있다. confidence_valid는 시간상 유효 여부이며 검출 성공 보증이 아니다.

## 동일 조건 전후 비교

baseline은 이번 작업 시작 시점의 황색선 개선본이다. 원래 C-Track/황색 개선 전 코드와 혼동하지 않는다. baseline 소스는 local_data/lane_validation/right_review/baseline/edgenode_perception에 보존했다. 이전 138개 manifest의 동일 경로/해시를 재생했고, 디렉터리 경계에서 각각 독립 tracker를 reset했다. 실제 timestamp가 없는 과거 자료에서 연속 프레임 수를 초 단위로 환산하지 않았다.

| 자료 / 항목 | 직전 개선본 | 이번 개선본 |
|---|---:|---:|
| 이전 저장 138장 좌측 관측 | 138 | 138 |
| 이전 저장 138장 양측 관측 | 99 | 119 |
| 이전 저장 138장 단측 | 39 | 19 |
| 우측 최대 연속 미검출 프레임 | 5 | 2 |
| 우측 관측/미검출 전환 수 | 49 | 33 |
| 연속 관측 우측 x 변화 중앙값(px) | .155 | .186 |
| confidence 중앙값 | .5841 | .5841 |
| CONFIRMED_PIXEL_PAIR | 55 | 55 |
| 새 실시간 저장 동일 69장 양측 관측 | 30 | 62 |
| 새 실시간 저장 69장 우측 최대 연속 미검출 | 5 | 1 |
| 새 실시간 저장 69장 우측 관측/미검출 전환 | 32 | 13 |

검출 끊김은 줄었으나 저장 138장의 위치 변화 중앙값은 조금 증가했다. 모든 지표가 개선됐다고 주장하지 않는다. 이 수치는 관측 빈도/연속성이지 accuracy가 아니다. 라벨 없는 전체 138장/69장의 accuracy/precision/recall은 null로 보존했다. 확정 픽셀 쌍 수가 증가하지 않은 점도 저신뢰 복구 후보를 확정 차선으로 올리지 않았음을 보여준다.

## 실제 영상의 수동 좌표 라벨 평가

원본 12장(138장 중 간격 표본 9장 + 새 runtime_v1의 처음/중간/끝 3장)을 별도 판독했다. 제가 원본을 시각 확인해 라벨 좌표를 작성했으며 사람 검수는 아직 없다(ASSISTANT_VISUAL_MANUAL_COORDINATES, human_reviewed=false). 반복된 정적 직선/해칭 경계 장면이고 학습/튜닝과 독립인 일반화 검증 세트가 아니다. 오른쪽 라벨은 보이는 흰색 해칭 가장자리로서 법적 주행 차선 ID는 UNKNOWN이다.

각 장의 좌/우 y=230,260,280 세 지점, 총 72점. 위치 판독 불확실성 약 ±4px, 평가 허용 8px. 예측 support 밖 지점/경계 부재는 FN, support 내 오차>8px는 FP와 FN, 일치 지점은 TP다. 이미지 전체 FP나 법적 차선 정확도를 평가하는 지표가 아니다. 각 장은 독립 reset해 픽셀 관측 자체를 평가했다.

| 라벨 지점 평가 | 직전 개선본 | 이번 개선본 |
|---|---:|---:|
| TP / FP / FN | 54 / 0 / 18 | 56 / 0 / 16 |
| 라벨 지점 precision | 1.000 | 1.000 |
| 라벨 지점 recall | .750 | .778 |
| 일치 지점 MAE(px) | 2.423 | 2.412 |

12장 72점에서 FP=0은 오검출이 없다는 보증이 아니다. 프레임별/side별 모든 라벨·예측·오차·단계 hit는 manual_final/frames.jsonl, 보라색 라벨 overlay는 manual_final/*.jpg에 있다. manual_labels.json은 사람 검수·수정 가능한 입력이다. 전체 138장을 사람이 라벨링한 결과로 보고하지 않는다.

## 실시간 최종 검증

15초 동안 독립 SHADOW 노드 raw=448, valid=448. 카메라 기록 관측자=449, 캡처 저장=69장(약 .2초 간격). 상태 메시지=596, 전부 FRESH, 시작 대기 및 INVALID=0. 관측자 종료 시점 차이로 fresh source_stamp 고유 기록은 447개다.

- 고유 447개 중 좌측 관측 447, 양측 관측 381, 단측 66.
- lane_status: CONFIRMED_PIXEL_PAIR 43, UNKNOWN 404.
- 처리시간 중앙값 16.07ms, p95 18.77ms, 최대 39.96ms(해독/파이프라인/debug encode·publish 호출 포함, heartbeat 전체 및 송신 지연은 별도).
- confidence 중앙값 .4993. stale가 없었다는 결과는 이 15초 창에 한정한다.

운영 노드에 적용하거나 장시간/다양한 실제 주행에서 검증한 것은 아니다. 다른 시간대 비교에서 변한 장면/프레임 수를 accuracy 개선 근거로 사용하지 않는다. 동일 이미지 69장 재생 비교를 별도로 제공한다.

## 곡선·교차로·횡단보도 및 오검출

기존 dataset/speed_sign/raw/images와 dataset/traffic_light/raw/images에서 균등 간격 12장을 확보해 원본·전후 debug를 확인했다. 가벼운 곡선, 교차로, 횡단보도, 유도 점선, 중앙 분리대, 화살표 장면을 포함한다. 큰 곡률/야간/가림 연속 주행은 검증하지 않았다. 파일별 장면·오인식 설명은 scene_reviews.json에 있다.

이 12장은 전후 모두 PAIR=2, SINGLE=9, LOST=1이고 전부 lane_status=UNKNOWN이었다. 개선된 partial-ridge 경로가 이 표본에서 추가 확정 차선을 만들지는 않았다. 하지만 경계 후보의 의미적 오류는 남는다:

- scene index 0: 잔디 가장자리/연석을 우측 차선 후보로 선택.
- index 3: 짧은 교차로 표시와 우측 연석을 쌍으로 묶음(confidence .241). 실제 현재 차로 쌍으로 볼 근거 부족.
- index 5: 노란선과 도로 가장자리를 쌍으로 묶음(.502). 횡단 구간/차로 용도 불명.
- index 2,8,10: 화살표·횡단 표시 조각이 경계로 선택됨.
- index 11: 종방향 근거 부족으로 LOST.

따라서 도로 가장자리·특수 표시 오검출이 해결되었다고 주장하지 않는다. UNKNOWN을 무시하고 left/right만 제어에 소비하면 위험한 오해가 생긴다. 도로 semantic 확인, 교정된 지도 association, 다중 경계 추적, 사람 라벨 확장이 남는다. 긴 가림을 과거 경계로 메우는 방식은 적용하지 않았다.

## 인접 차선 및 APF 연동

상세 설계는 lane_adjacency_apf_shadow_design.md에 작성했다. 지도 809개 링크 중 좌 인접 연결 190개·우 180개를 활용할 수 있지만 정합/변경 허가가 미검증이고 실제 boundary 도형은 subset에 없다. 현재 track_id는 지도 lane_id가 아니다. 교정된 pixel→base_link→map 투영, 같은 방향 링크 association 및 추가 관측 경계가 필요하다.

원래 route hash/version·link sequence·station·geometry를 immutable snapshot으로 보존하고, 갱신되는 20m local_path는 별도 참조한다. APF는 map 미터 좌표의 회피 경로 후보 생성에만 사용한다. OpenCV 경계는 target corridor의 관측 근거로 쓰고, 반발력을 조향에 더하지 않는다. 차량 후미가 불확실성을 포함한 장애물 후단을 완전히 통과했는지 확인한 뒤 원래 route로 연속 복귀 후보를 만들고 footprint/동적 장애물/경계/곡률을 다시 검증하는 구조다. 구현·제어 연결은 하지 않았다.

## 수정 파일·검증

- edgenode_perception/lane_tracker.py: 제한된 흰색 ridge 재적합, 단계 진단.
- edgenode_perception/lane_pipeline.py: 단기 관측 ID·근거 score, 메모리 만료, 단계 출력.
- edgenode_perception/lane_detection_node.py: 큐 제한, 처리/수신 시점 분리, freshness 사유 및 영구 만료.
- config/lane_detection.kcity.yaml: white_partial_ridge_enabled=true.
- test/test_lane_stability.py: 관측 ID/만료, 도로 포장·횡단 표시, WAITING/timeout, 큐 상한 회귀.
- tools/perception/check_lane_shadow.py: 저장 영상 source stamp/frame ID manifest 추가.
- tools/perception/evaluate_lane_stability.py: snapshot/현재 코드 독립 재생·관측 연속성·debug 비교.
- tools/perception/evaluate_lane_manual.py: 직접 작성한 라벨 지점 평가·마스크/후보/최종 관측 분석.
- 이 보고서와 lane_adjacency_apf_shadow_design.md.

기존 legacy/ROS/황색 테스트와 신규 안정성 테스트 총 39 passed. 오래된 geometry 무효화, 실패 후 상태 부활 방지, 제어/도로 permission 비활성 등을 검증했다. perception_node.py 변경 없음. 기존 YOLO/LiDAR/APF/Planning/Control 소스는 이번 작업에서 편집하지 않았다.

산출물 루트: local_data/lane_validation/right_review/
- baseline/: 수정 전 코드
- recorded_final/: 같은 138장 최종 비교
- current_final/: 같은 새 실시간 저장 69장 전후 비교
- runtime_final/: 최종 실시간 상태와 원본/캡처 timestamp manifest
- manual_labels.json, manual_final/: 수동 좌표 및 프레임별 평가
- scene_pool.json, scene_reviews.json, scene_eval/: 비직선 특수 장면과 오류 기록
- scripts/: 원본 contact sheet·추가 장면 표본 생성 스크립트(이번 조사 경로 고정)

재현: 컨테이너에서 /opt/ros/humble/setup.bash를 source하고 PYTHONPATH 앞에 /workspace/ros2_ws/src/edgenode_perception을 추가한다. evaluate_lane_stability.py --manifest <138장 또는 captures.jsonl> --baseline <right_review/baseline> --output <새 경로>, evaluate_lane_manual.py --labels <manual_labels.json> --baseline <baseline> --output <새 경로>를 사용한다. check_lane_shadow.py는 별도 remap을 갖고 있으며 운영 노드 재시작을 요구하지 않는다.

남은 작업은 사람 검수 라벨/독립 장면 확대, 도로 semantic 오검출 해결, 실제 교정·미터 변환/지도 정합, 인접 LaneContext·OriginRouteSnapshot shadow 구현, 장애물 완전 통과와 복귀 후보의 시퀀스 검증이다. 이번 결과만으로 APF 차선 변경이나 실제 조향을 활성화할 수 없다.
