# OpenCV 3단계 — 실제 EDLines와 기하학적 차선폭 검증

2026-11-10. 현재 `planning`에서 코드 수정·비교 평가·테스트·빌드를 수행했다. 추가 브랜치·커밋·GitHub 푸시는 하지 않았다. 호스트 `/home/han/EdgeNode/ros2_ws`는 컨테이너의 `/workspace/ros2_ws`다.

**실제 EDLines와 상대/법선 폭 검증 구현·회귀는 완료했다. 실제 기록에서 잘못된 차선 선택이 감소했다는 증거는 아직 없다.** 기존 373개 입력의 선택·위치·신뢰도를 유지하면서 별도 검증 근거와 불일치를 추가했다. 실제 BEV는 UNCALIBRATED이고 미터 폭 출력은 전부 차단됐다. 라벨 없는 검출 개수·일치 수를 정확도로 부르지 않는다.

## 1. 구현과 의존성 확인

사용한 검출기는 설치된 OpenCV 4.5.4 `cv2.ximgproc.createEdgeDrawing()`의 `detectEdges()` + `detectLines()`다. [OpenCV 공식 EdgeDrawing 문서](https://docs.opencv.org/4.13.0/d1/d1c/classcv_1_1ximgproc_1_1EdgeDrawing.html)는 이 클래스가 EDLines를 구현한다고 명시한다. 실제 설치 버전의 `/usr/include/opencv4/opencv2/ximgproc/edge_drawing.hpp`와 Python API도 확인했다. **LSD/FastLineDetector/Hough/ELSED로 대체하지 않았다.**

컨테이너에는 python3-opencv 및 libopencv-contrib4.5d/개발 패키지가 이미 설치되어 있었다. 의존성 설치·업데이트·vendor 코드는 추가하지 않았다. 기존 package.xml의 python3-opencv 의존성을 유지한다. 다른 환경에 ximgproc/EdgeDrawing이 없으면 UNAVAILABLE을 기록하고 기존 검출을 유지한다. 이름만 EDLines로 둔 대체 backend는 없다.

설치 버전에는 getSegmentIndicesOfLines 바인딩이 없다. 원래 ED edge-chain 번호를 얻었다고 주장하지 않고, 반환 선분 끝점의 거리와 방향·중첩 지지 구간으로 연결 관계를 계산한다. 길이·각도·위치·연결 ID, 도색 체인의 방향 변화·잔차·도색 폭·시간적 위치/방향 비교를 결과에 기록한다.

## 2. 후보 구성과 기존 검출기 결합

새 lane_edlines.py는 원본 회색 영상에서 EDLines를 실행한다. 입력은 내부 최대 640×480로 균일 축소하고 결과를 원래 영상 좌표로 복원한다. 현재 ROI와 실제 영상 범위 안의 연속 구간만 사용하며 도색 마스크 근처 선분을 선별한다. 이 마스크는 후보 선택에 쓰이며 EDLines 자체를 다른 검출기로 바꾸지 않는다. 과도한 native edge-chain, 선분 예산 초과, native 오류는 명시적인 UNSTABLE/DEGRADED로 처리한다.

선분을 차선 중심으로 바로 취급하지 않는다. 중첩 지지·근접 방향·도색 선폭을 가진 edge 두 개 사이에서 원본 밝기/색상과 양측 대비를 확인한 뒤 도색 중심을 만든다. 가까운 끝점과 국소 방향 변화로 여러 중심 선분을 연결해 곡선도 처리한다. 직선의 전역 평행성만으로 차선을 승인하지 않는다. 짧고 불연속한 체인과 폐곡선 표시 내부의 체인은 별도로 거부 이유를 남긴다.

마름모 유사 폐곡선, 횡방향 표시, 복합 문자/화살표·분기 형상을 검출하되 semantic_verified=false로 둔다. 횡방향 표시를 실제 정지선이라고 확정하지 않고 stopline?로 표시한다. ROI에 일부만 들어온 마름모나 잘린 문자는 완전한 폐곡선으로 인식하지 못할 수 있다.

기존 lane_tracker.py는 바이트 단위로 보존했다. 새 결합기는 기존 모든 후보와 선택된 좌우 경계 각각에 대해 EDLines 체인의 공통 지지, RMS 위치 차이, 방향 차이와 별도 score를 비교한다. 독립 ED 체인 페어의 픽셀 폭·원근 변화·곡률 관계도 기록한다. 일치하면 AGREEMENT_ADDS_GEOMETRIC_EVIDENCE, 불일치하면 RETAIN_LEGACY_DISAGREEMENT를 기록하며 양쪽 근거와 점수를 보존한다. 두 score는 서로 교정된 확률이 아니다.

EDLines 미사용·예산 초과·불안정·지지 부족 또는 시간적 불일치만으로 기존 경계를 폐기하지 않는다. 자동 거부는 정상 backend, 마름모 유사 폐곡선, 그 주변 실제 EDLines 3개 이상, 낮은 신뢰도 단일 후보와 70% 이상 중첩이 모두 충족될 때만 적용한다. 이 경우 REJECT_CLOSED_MARK로 명시하고 기존 후보를 legacy_result에 보존하며 현재 차선 좌표·신뢰도·관련 이력을 비운다. 문자·정지선 의심만으로는 기존 결과를 제거하지 않는다.

외곽 위치·큰 기울기와 EDLines 불일치가 함께 있는 경계는 OUTER_CURB_OR_ROAD_EDGE_SUSPECT로 표시한다. 2D 도색/기하만으로 연석 높이와 실제 차선 의미를 확정할 수 없어 이를 자동 연석 정답으로 승격하지 않았다.

## 3. 기하학적 차선폭 검증

새 lane_geometry_validation.py는 **현재 양쪽 관측**이 있을 때만 측정한다. 기본 lane width와 단일 경계의 inferred center는 실제 폭 측정에 쓰지 않는다. default_width_used=false는 검증 모듈의 측정 정의이며, 기존 tracker의 단일 중앙 추정 기능을 삭제했다는 뜻이 아니다.

- UNCALIBRATED: 공통 영상 지지에서 픽셀 폭 profile, crossing, 원근에 따른 폭 trend 잔차, 좌우 곡률 관계와 이전 프레임의 같은 y 위치 대비 상대 폭 변화를 검사한다. RELATIVE_PIXEL_CONSISTENT는 실제 도로 폭이나 실제 차선 정답 승인이 아니다. metric_profile_m=[], lane_width_m=null, lane_width_validated=false를 유지한다.
- 보정 유효: 검증된 BEV의 현재 관측 경계를 평면 좌표로 옮기고 공통 전방 범위 안에서 중심선 법선과 두 관측 polyline의 교점을 구한다. 교점이 지지 범위 안에 있는 샘플만 사용하며 기본 폭·외삽으로 채우지 않는다. 관측이 접히거나 공통 범위/교점이 부족하면 미확정이다.
- 법선 폭 sample profile의 일관성과 명시적 설정 범위(현재 1–8m)를 검사한다. 이 범위는 조정 가능한 plausibility 한계이며 기본 차선폭이나 도로 표준이라고 가정하지 않는다. 주 출력은 유효 법선 폭들의 중앙값과 전방 관측 범위다. 여러 샘플 중앙값을 특정 한 위치의 측정으로 표기하지 않는다.
- METRIC_GEOMETRY_CONSISTENT와 lane_width_validated=true는 GEOMETRY_ONLY_NOT_LANE_IDENTITY 범위의 기하 검증이다. calibration_verified·road_boundary_verified·차선 의미·정답 오차 검증은 서로 다르다.

실제 MORAI에는 새 보정 artifact를 승인하거나 임의 K/왜곡/optical TF/노면 높이를 넣지 않았다. 현재 설정의 빈 bev_calibration_path와 UNCALIBRATED를 유지했다. 비영 왜곡·프레임/해상도·노면 조건을 검사하는 기존 BEV 승인 게이트도 변경하지 않았다.

## 4. 기존 361프레임·12장 회귀

2단계 전체 Python 소스를 local_data/lane_edlines_stage3/stage2_snapshot에 보존했다. 기존 1·2단계 결과와 변경 금지 소스 파일 SHA-256 304개가 작업 전후 일치한다. 비교는 동일 이미지 bytes/SHA-256을 보존하고 2단계 프로필과 3단계 프로필을 각각 독립 상태로 실행했다. 12장은 독립 장면이므로 이미지마다 reset하며 시간적 통계를 계산하지 않는다.

| 데이터·버전 | 왼쪽 관측 | 오른쪽 관측 | 양쪽 | 신뢰도 중앙값 | pipeline 중앙값 ms | debug 포함 중앙값/p95 ms |
|---|---:|---:|---:|---:|---:|---:|
| 연속 361프레임 · 2단계 | 361 | 347 | 347 | 0.598 | 11.55 | 12.69 / 14.27 |
| 연속 361프레임 · 3단계 | 361 | 347 | 347 | 0.598 | 23.23 | 24.83 / 26.10 |
| 독립 12장 · 2단계 | 4 | 4 | 1 | 0.043 | 10.53 | 11.41 / 43.44 |
| 독립 12장 · 3단계 | 4 | 4 | 1 | 0.043 | 21.22 | 23.35 / 28.93 |

두 데이터셋에서 기존 성공 페어 손실은 0개다. 373개 전체 입력의 detection_mode, center_x_px, confidence가 2단계와 동일함도 확인했다. 따라서 이 실제 기록에서 자동 선택/오선택이 줄었다고 보고할 수 없다. 새 거부 규칙과 보정 폭 계산의 양성/음성 경로는 별도의 합성·결합 테스트로 검증했다.

연속 영상: 왼쪽 관측 361개, 오른쪽 관측 347개가 각각 EDLines와 일치했다. 양쪽이 관측된 347개에서 상대 픽셀 폭이 일관됐고, 나머지 14개에는 관측 페어 부족을 기록했다. 두 방법이 같은 영상의 같은 도색/경계에 속을 수 있으므로 이 일치 수는 정확도가 아니다.

연속 관측 위치 변화의 중앙값/p95는 양쪽 버전에서 동일하다. 왼쪽 0.010/0.038px, 오른쪽 0.087/0.957px다. 오른쪽 관측↔소실 전환 26회, 최장 소실 2프레임도 동일하다. 3단계의 추가 위치 오차 개선을 주장하지 않는다.

처리시간은 Python 3.10.12 / OpenCV 4.5.4, 동일 컨테이너의 순차 실행 wall-time이다. pipeline은 렌더링 전까지, debug는 모자이크·선분·의심 표시 렌더링까지 포함한다. JPEG 디코딩/인코딩·ROS 비용은 제외한다. 짧은 12장 p95는 초기화·실행 순서 영향을 받으므로 3단계가 빨라졌다는 증거가 아니다. 실제 BEV는 미보정이라 이 시간은 보정된 full warp 비용을 대표하지 않는다.

## 5. 실제 사례 개별 분석

12장에서는 EDLines 상태가 OK 6개, NO_PAINT_CHAINS 6개였다. 독립 사진의 결합 결과는 AGREEMENT 1개, DISAGREEMENT 유지 3개, 기타 기존 유지 8개다. 정답 라벨은 모두 없음이며 accuracy/precision/recall은 null로 둔다.

| 인덱스 | 3단계 분석 |
|---:|---|
| 00 | 2단계에서 이미 LOST. 복합 표시 의심만 추가; 차선 관측 없음. |
| 01 | 2단계에서 이미 LOST. 신규 페어 승격 없음. |
| 02 | 횡방향·분기 표시 근거. 기존 LOST 유지. |
| 03 | 낮은 신뢰도 오른쪽 단일 후보에 대응하는 ED 체인 지지 없음. 무조건 폐기하지 않음. |
| 04 | 외곽·비스듬한 오른쪽 경계와 EDLines가 불일치해 연석/노면 경계 의심으로 기록. 기존 후보 유지. |
| 05 | 기존 성공 페어 양쪽 모두 EDLines와 일치. 횡방향 표시가 공존하지만 기존 페어 유지. |
| 06 | 오른쪽 외곽 경계가 EDLines와 불일치. 연석 의심 표시 후 기존 단일 관측 유지; 오선택 해결은 아님. |
| 07 | 노면 문자/횡방향 표시 후보가 있으나 안정된 도색 체인 없음. 기존 낮은 신뢰도 단일 결과 유지. |
| 08 | 노란색 단일 후보와 EDLines 체인이 불일치. 양쪽 근거를 기록하고 기존 후보 유지. |
| 09 | 기존 LOST. EDLines만으로 신규 차선 승격하지 않음. |
| 10 | 문자·분기·횡방향 표시 의심. 기존 낮은 신뢰도 단일 결과 유지. |
| 11 | 횡방향·분기 표시만 관측. 기존 LOST 유지. |

4번·6번은 연석/외곽 경계로 의심되지만 기존 선택을 그대로 유지한 미해결 사례다. 7·10번의 문자·횡방향 표시에도 자동 거부를 적용하지 않았다. 근거가 약한 경우 거부를 강하게 만들어 관측 개수만 줄이는 방식으로 개선을 주장하지 않았다. 실제 오선택 감소를 검증하려면 이 사례의 차선/연석/마름모/정지선 라벨과 다양한 주행·곡선 장면이 필요하다.

## 6. 시각화·실시간 확인

원본 카메라 패널을 유지한다. 마스크 패널에 magenta=기존 tracker 후보, cyan=EDLines 선분, green=도색 중심 체인, red=의심 표시 영역을 겹친다. 하단 관측 패널은 yellow/blue=기존 raw 선택, green=시간 필터, red=실제로 거부된 표시 후보, orange=유지된 연석 의심 경계로 구분한다. 폭과 검증 상태·좌우 연결·결합 action을 표시하고 정보 band에 어두운 배경을 넣었다. 물음표 표시는 정답 분류가 아니다.

기존 진단 도구로 실제 MORAI를 10초 제한 관측했다. 기준/개선/BEV 영상 187/186/186개, geometry 280개 중 280개가 FRESH였다. BEV 상태는 전부 UNCALIBRATED, 미터 출력 차단=true다. callback 중앙값 48.26ms는 비교용 원형 검출기·EDLines·JPEG·3개 출력까지 포함한다. 약 30Hz 입력의 모든 프레임 처리나 실시간 주행 성능을 보장하지 않는다. 노드 로그는 비어 있고 진단 프로세스는 정상 종료했다.

실시간 baseline 토픽은 기존 원형 KCITY를 보여주며, 위 회귀 표의 baseline은 보존된 2단계 구현이다. 둘을 같은 비교 기준이라고 섞지 않았다. 기존 ROS 토픽·메시지 header·stale 무효화·/ctrl_cmd 발행 구조를 변경하지 않았다.

## 7. 테스트·빌드·수정 파일

관련 pytest **90 passed**: 기존 70개와 새 20개. 실제 native EDLines의 직선/곡선 도색 체인, 마름모/문자/횡방향 표시, backend 없음/불안정 시 기존 유지, 폐곡선 positive evidence 결합 및 현재 좌표/이력 정리, ED 시간 이력 만료, 원본 해상도/ROI 좌표 복원, 기울어진 평행 경계·동심 곡선의 법선 폭, 교차/접힘/비중첩/미보정/단일 관측 차단을 포함한다.

합성 보정의 기울어진 평행 경계에서 횡방향 3m와 실제 법선 거리 3/sqrt(1+0.25²)를 구분해 확인했다. 곡선은 동심 경계 3m를 확인했다. 전체 파이프라인에서는 알려진 3m paint fixture의 법선 폭이 허용 범위 ±0.15m 안이었다. 이것은 실제 MORAI 거리 정확도 증거가 아니다. 운영 생성자가 SYNTHETIC_TEST artifact를 거부하는 기존 규칙을 유지한다.

Perception colcon build 성공(1 package finished). 기존 install의 morai_ros2_msgs/edgenode_control/edgenode_planning을 의존성으로 사용하고 build/install/log를 local_data/lane_edlines_stage3 아래로 분리했다. 기존 운영 설치·운영 노드·센서 설정·Localization·Planning·Control·APF는 변경하지 않았다. 차량 제어 연결은 추가하지 않았다.

- 신규: `edgenode_perception/lane_edlines.py`, `edgenode_perception/lane_geometry_validation.py`, `test/test_lane_edlines_stage3.py`, 본 보고서.
- 수정: `edgenode_perception/lane_pipeline.py`, `edgenode_perception/lane_visualization.py`, `config/lane_detection.kcity.yaml`, `tools/perception/evaluate_lane_stability.py`.
- 보존: `lane_tracker.py`, `lane_mask_legacy.py`, `lane_mask_color.py`, `lane_roi.py`, `lane_bev.py`, `lane_detection_node.py`는 2단계와 바이트 단위 동일.
- API 기본값은 lane_edlines_enabled=false, lane_geometry_validation_enabled=false. 개발 YAML에서 명시적으로 true이며 enabled=false 유지, 보정 경로는 빈 값이다.

## 8. 산출물·재현

- `local_data/lane_edlines_stage3/release_sequence/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}`
- `local_data/lane_edlines_stage3/release_scenes/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}`
- `local_data/lane_edlines_stage3/case_review.json`: 12장 개별 근거·비교·해시, 정답 null.
- `local_data/lane_edlines_stage3/case_previews/case_{03,04,05,06,07,08,10}.jpg`: 읽기 쉬운 사례별 디버그.
- `local_data/lane_edlines_stage3/synthetic/{straight,curve,diamond,stopline,text}.{jpg,json}`: 합성 예시, 실제 정답 자료와 구분.
- `local_data/lane_edlines_stage3/live_debug/{summary.json,reports.jsonl,improved_*.jpg,bev_*.jpg,node.log}`
- `local_data/lane_edlines_stage3/{tests.log,build.log,preservation_hashes.json}` 및 `stage2_snapshot/edgenode_perception/`.

컨테이너에서 ROS/기존 install setup을 source하고 PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:$PYTHONPATH를 설정한다. evaluate_lane_stability.py에 --stage3 --baseline /workspace/local_data/lane_edlines_stage3/stage2_snapshot --manifest <기존 manifest> --output <새 경로>를 전달한다. 독립 사진에는 --independent-images를 추가한다. 미터 검증은 실제로 승인된 artifact와 기록에서 확인한 --image-frame이 있을 때만 수행한다. 기존 1·2단계 결과는 덮어쓰지 않았다.
