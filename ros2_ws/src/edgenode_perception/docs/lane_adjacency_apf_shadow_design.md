# K-City 차선 식별·APF 연동 설계 (구현/제어 연결 전)

현재 출력은 이미지 픽셀 경계 후보다. CONFIRMED_PIXEL_PAIR는 영상상의 쌍 품질 기준이며 도로 경계·차선 ID·차선 변경 허용을 뜻하지 않는다. bus_lane_status/lane_change_permission=UNKNOWN, road_boundary_verified=false, calibration_verified=false, actuation_enabled=false를 유지한다. 이 문서는 설계이며 Planning/Control/APF 구현을 변경하지 않았다.

## 기존 자료와 적용 가능 범위

`local_data/kcity_mgeo/link_set.json`에는 809개 링크, 왼쪽 인접 목적 링크가 있는 항목 190개와 오른쪽 180개가 있다. 필드는 left_lane_change_dst_link_idx/right_lane_change_dst_link_idx, 원천 ngii.L_LinkID/R_LinkID 및 LaneNo다. 이는 토폴로지 가설이며 차선 변경 허가가 아니다. 중앙선·버스전용차선·교차로·반대방향·누락 링크와 경계 종류를 별도 검증해야 한다. 현재 subset은 link/node/global_info만 있고 차선 경계 도형은 포함하지 않는다. 링크 중심만으로 실제 도로 폭·주행 가능 polygon을 만들지 않는다.

`MapMatcher`는 map 내 위치·방향으로 link_id와 오차를 반환한다. 카메라의 가장 가까운 선에 법적 lane_id를 부여하는 기능은 없다. 링크 사이 heading·station 중첩·거리·진행방향 및 인접 관계의 상호 일관성을 확인한 뒤 영상 경계와 association 가설을 만든다. 여러 후보가 비슷하면 AMBIGUOUS/UNKNOWN이다. 지도 morai_alignment_verified=false이므로 현재는 ID 확정 근거가 부족하다.

Planning의 `/planning/local_path`는 map frame의 nav_msgs/Path이고 기본 20m horizon이다. LocalPathPlanner는 원래 경로 segment_index/segment_fraction/arc 진행률을 보존한다. 매번 갱신되는 20m local_path만 저장하면 장애물 이후 복귀 기준이 없어질 수 있다. 원래 전역 route 버전과 연속 원본 링크·segment·arc 구간을 함께 보존해야 한다.

## 제안 인터페이스

- BoundaryObservation: source_stamp, ingress/processing/output age, freshness_status, image_frame_id, image_size, pixel polynomial/support, 실제 관측 샘플 범위, track_id, association_hits, evidence_score, overall confidence, marking_type=UNKNOWN. 현재 track_id는 짧은 영상 추적용이며 법적 lane_id가 아니다.
- LaneHypothesis: hypothesis_id, left/right boundary track refs, center_source(OBSERVED_PAIR/INFERRED_WIDTH), centerline_px 및 공통 관측 support, map_link_candidates[{id,station,heading/distance residual}], lane_id=null 또는 검증된 ID, semantic_status, calibration_version, source stamps, conflict reasons. 한쪽 미관측을 observed=true로 채우지 않는다.
- LaneContext: current, adjacent_left/right hypotheses, origin_route_ref, map_hash, transform_version, timestamp/skew bounds. 인접 차선은 실제 추가 경계·같은 방향 지도 연결·교정 근거가 모두 필요하다. 2개 선으로 옆 차선 중심을 임의 생성하지 않는다. 인접 차선 정보가 없으면 UNKNOWN이다.
- OriginRouteSnapshot (immutable): maneuver_id, map_hash, route_hash/version, capture_stamp, origin_link_sequence, original XYZ/XY route geometry 또는 불변 저장소 참조, segment_index/fraction, station_s, map frame, pose/transform version. 실시간 현재 lane_id가 변해도 origin 참조를 덮어쓰지 않는다. 새 route/map/교정 버전, simulator reset 또는 큰 localization 불연속이면 maneuver를 무효화하고 재확인한다.
- ShadowPathCandidate: path_xy_m/frame=map, source=APF_SHADOW, origin_route_ref, target_hypothesis_id, obstacle_ids 및 measurement stamps, boundary containment/clearance/curvature/continuity 결과, approved=false, actuation_enabled=false. 후보와 검증 결과를 별개로 보존한다.

## 좌표계·교정

영상: 원점 좌상단, u 오른쪽·v 아래, 단위 px, x=f(y)이며 실제 영상 관측 범위에서만 유효하다. Camera-1이라는 frame 이름만으로 ROS optical axis가 검증되었다고 간주하지 않는다. optical frame은 x 오른쪽/y 아래/z 전방이어야 한다. base_link는 x 전방/y 좌측/z 위. map은 local ENU, +X East/+Y North이다.

지도 원천 EPSG:32652, local origin [302459.942,4122635.537,0], XY=UTM XY-origin. Z는 원래 타원체고이며 MORAI 수직 정합 미검증이다. Frenet s는 보존한 원래 경로 누적 거리, d는 경로 접선 기준 왼쪽 양수다. 이미지 x 증가와 차량 d 증가는 서로 다른 방향이므로 부호를 변환으로 검증한다.

기존 `calibration_review/morai_camera_current.json`에는 640×480, focalLengthpixel=320, principalPoint=(320,240), cameraFOV=90°, lensDistortion=[0,0,0], 위치 (1.85,0,0.98), 회전 (roll=0,pitch=8.55,yaw=0)이 있다. 이 파일은 이전 수집 설정의 근거다. 현재 센서와의 일치, fx/fy와 distortion 모델, MORAI Euler 순서/축/부호, optical→base 변환을 다시 확인해야 한다. native_camera_info_evidence.txt에 따르면 native CameraInfo는 K/D/R/P 등이 0인 사례가 있어 빈 메시지를 교정으로 신뢰하면 안 된다. 이전 LiDAR 투영 검증이 있어도 지면 차선의 미터 변환 검증을 대체하지 않는다.

미터 변환에는 동기화한 K,D,검증된 T_base_camera, 카메라 높이/피치 및 현재 도로 평면(n,d), T_map_base와 covariance, source stamp/time skew가 필요하다. 왜곡 보정 후 r=K^-1[u,v,1], p_base=t+lambda Rr, lambda=-(n·t+d)/(n·Rr)로 ray-plane 교차를 구한다. lambda>0이고 지평선에서 충분히 떨어진 경우에만 사용한다. 분모가 작거나 평면 가정이 깨지는 경사·턱·교차로에서는 불확실성을 키우거나 UNKNOWN으로 거부한다. 검증된 측정점/실제 차선 폭/거리로 잔차와 covariance를 평가한 뒤 미터 출력을 추가한다. default_lane_width_px_640=280은 미터 차로 폭이 아니다.

## APF 사용 흐름

관측/지도/교정 검증 → 원래 route snapshot 고정 → 장애물 기반 APF 후보 생성 → target lane corridor 내 위치·전체 차량 footprint·동적 장애물 전후 여유·곡률/조향률/연속성 검증 → 옆 차선 유지 후보 → 장애물 완전 통과 확인 → origin route로 복귀 후보 생성·재검증 순서다. 후보 생성 중 원래 local/global path를 APF 결과로 덮어쓰지 않는다.

상태 제안: IDLE → ASSESS → CHANGE_CANDIDATE → ADJACENT_HOLD → PASS_VERIFY → RETURN_CANDIDATE → ORIGIN_REACQUIRED. 어느 상태에서든 fresh/교정/차선·지도 association/장애물 근거가 무너지면 UNKNOWN_HOLD로 간다. 이는 SHADOW 상태 기계 설계이며 차선 유지나 조향 명령을 발행하지 않는다.

OpenCV는 관측 차선 경계와 target lane 중심 오차를 제공한다. 경계가 가려졌을 때 예측은 별도 inferred 데이터이며 새 관측으로 표시하지 않는다. APF는 장애물 회피 경로 후보를 만드는 데만 쓴다. 반발력 벡터를 steering 명령에 더하지 않는다. 향후 별도로 승인/검증된 경로가 있을 때도 기존 경로 추종기는 경로를 추종하도록 유지한다.

PASS_VERIFY는 단순히 차량 중심이 장애물 중심을 지났다는 조건이 아니다. 원래 route station에서 차량 후미 위치가 장애물의 길이·uncertainty·시간 예측을 포함한 최대 station보다 충분히 앞서고, 복귀 swept footprint가 원 차선의 전후 차량 및 장애물 reachable region과 겹치지 않아야 한다. 현재 보행자 중심/radius 정보만으로 모든 차량의 후단 범위를 안다고 간주하지 않는다. 누락/소실을 통과의 증거로 사용하지 않는다. 경로 horizon이 복귀 종점을 포함하지 않으면 먼저 보완하고 후보를 거부한다.

복귀 곡선은 현재 lateral offset/heading/curvature에서 origin reference의 d=0으로 연속적으로 이어지는 후보(예: 경계조건을 갖는 5차 lateral profile)로 만들 수 있다. 복귀 길이는 속도·곡률·장애물·경계 여유 검증으로 결정한다. 고정 거리만으로 안전을 확정하지 않는다. ORIGIN_REACQUIRED는 같은 origin route/link station에 대한 pose association, 관측 경계 일치, lateral/heading 오차 및 일정 시간 유지가 모두 필요하다.

기존 `apf_shadow.py`는 bounded Frenet 후보와 footprint/road polygon 검사를 갖지만 approved=false이며, sampled polygon 검사는 안전 증명이 아니다. 현재 차선 픽셀을 road_polygon 인자로 넘길 수 없다. 동일 map 미터 좌표와 검증된 도로 corridor가 먼저 필요하다.

## 다음 구현·검증 순서

1. 사람 검수 라벨 확대: 다양한 curve/교차로/횡단보도·부호/표시·가림에서 경계·종류·관측 불가 구간을 라벨링하고 독립 holdout을 구성한다.
2. 교정/지면 투영·map 정합·시간 동기 검증. XY 및 경사에서 거리 잔차/허용 오차를 확정한다.
3. LaneContext/OriginRouteSnapshot의 읽기 전용 shadow 구현 및 지도 association 충돌/route reset 테스트.
4. 인접 차선의 추가 관측 경계와 법적 변경 가능성 근거 확보. UNKNOWN이면 후보 승인 불가.
5. APF 후보와 corridor/장애물 예측/차량 footprint/복귀 검증을 별도 shadow로 재생. 차선 변경·옆 차선 유지·완전 통과·복귀에 대한 시퀀스 라벨과 실패 시나리오 평가.
6. 이 단계들이 끝나기 전에는 제어 연결하지 않는다. 이번 작업에서는 운영 노드, YOLO, LiDAR, Planning, Control, APF 자체를 변경하지 않았다.
