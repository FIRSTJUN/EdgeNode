# K-City 차선 변경·유지·복귀 SHADOW 구현 보고

2026-11-10. 기존 lane_right_stability_review.md 및 lane_adjacency_apf_shadow_design.md를 바탕으로 독립 구현했다. 실제 조향·속도·제동 명령은 연결하지 않았다. 모든 결과는 mode=SHADOW_ONLY, approved=false, actuation_enabled=false다. shadow_feasible은 구현된 후보 검사 통과 여부이며 운행 승인이나 안전 인증이 아니다.

상태기계 전체 순서는 합성 pose 시퀀스로 검증했다. 실제 K-City에서는 입력 근거가 부족해 UNKNOWN 정지 후보가 나왔으며, 실제 차선 변경 성공으로 보고하지 않는다.

## 1. 구현 기능과 기존 시스템 재사용

새 모듈 세 개:

- lane_maneuver_context.py: 기존 Planning MapMatcher/NGII 링크를 읽기 전용으로 재사용, 현재·인접 링크의 위치/방향/좌우/상호 연결 검증, 카메라 경계 미터 투영과 지도 경계 일치 검사.
- lane_maneuver_shadow.py: 불변 원래 경로 snapshot, 일곱 상태, 기존 APF의 반발 비용에 따른 좌우 후보 순위, 지도 중심선으로 연결·유지·복귀하는 C2 후보 및 점유/곡률 검사.
- lane_maneuver_shadow_node.py: 기존 토픽을 구독하는 별도 ROS2 노드. 상태·Path·MarkerArray만 /shadow/lane_maneuver/*로 발행.

기존 APF의 generate, objects, footprint_clearance, road_contains, LIMIT를 재사용했다. APF 원래 출력은 최대 2m 내의 회피 후 복귀 bump이므로 이것을 옆 차선 유지 경로로 사용하지 않았다. 기존 APF의 좌우 비용은 후보 순위에 사용하고, 실제 차선 전환 형상은 인접 링크 중심선으로 연결한 후 별도 검사한다. 따라서 기존 APF bump의 geometry_feasible과 새 차선 변경 후보의 geometry_feasible은 서로 다른 형상에 대한 결과다. 반발력을 조향에 합산하지 않는다.

YOLO는 기존 PersonDetectorNode와 로컬 /workspace/yolo26n.pt를, 카메라–LiDAR 시간 쌍/ground plane/추적은 기존 PedestrianFusionNode를 재사용했다. 동작 코드를 복제하거나 변경하지 않았다. 실제 검증용 runner는 기존 소스 노드를 별도 이름으로 생성하고 모든 출력 토픽을 /shadow/lane_maneuver/source/*로 remap했다.

Planning은 global/local nav_msgs/Path와 현재 지도 매칭 토픽을 제공한다. 기존 Control은 local_path·odom·target speed/error를 받아 Pure Pursuit와 PID를 통해 CtrlCmd를 발행하는 구조다. 새 노드는 /planning/*, /control/*, /ctrl_cmd, /pedestrian_test/*에 발행하지 않으며 기존 Control 구독 입력을 교체하지 않는다. Pure Pursuit/PID/Localization/Planning/Control 및 기존 운영 인식/APF 소스는 그대로다. 보호 대상 125개 파일의 작업 시작/종료 SHA256을 비교했고 변경 0개였다.

## 2. 현재 차선·인접 차선과 원래 경로 보존

지도는 local_data/kcity_mgeo: 809개 링크, 좌측 인접 연결 190개·우측 180개. MapMatcher 결과는 candidate_current_link_id이며 다음 근거가 모두 있어야 current_lane_id를 확정한다.

- map 파일 hash와 검증된 정합 근거/유효기간 일치.
- 위치/방향 residual 제한, 가까운 두 링크가 비슷한 경우 AMBIGUOUS 거부.
- 양측 차선 관측 및 confidence>=.6, 최신 source/receive 시각.
- 검증된 교정/ground plane으로 변환된 각 관측 경계와 해당 지도 경계의 최대 residual<=.6m.

인접 링크는 reciprocal adjacency, 같은 진행 방향(heading 차이<=20°), 거리 2.5–6.5m, 실제 좌/우 위치 부호를 검사한다. 필드에 인접 링크 ID가 있다는 이유만으로 변경을 허용하지 않는다.

기존 OpenCV의 candidate_decisions에 이미 존재하는 fit/support/quality를 재사용해 세 번째·네 번째 관측 경계를 미터로 투영하고 지도 인접 차선 경계에 대응한다. quality>=.6, 실제 support>=.1H, 서로 다른 두 후보가 필요하다. 추가 관측 경계가 없거나 지도와 어긋나면 인접 차선은 UNKNOWN이다. 새 인식 모델이나 기본 폭으로 보이지 않는 경계를 만들지 않는다. 추가 경계 픽셀 hypothesis 입력도 지원하지만 전달된 preprojected 좌표는 신뢰하지 않고 adapter에서 재계산한다.

차선 변경 허가는 별도의 reviewed permission record가 필요하다. from_lane/to_lane, allowed=true, verified=true, 근거, 만료 시각, region_polygon이 있어야 하며 후보의 전체 차량 footprint가 허가 구역 안에 있어야 한다. 왕복 방향 허가는 독립적이다. NGII LaneNo·L/R_LinkID·황색/흰색 색상만으로 허가하지 않는다. 현재 subset에는 실제 boundary/corridor 도형이 없으므로 외부 검증 근거가 없으면 승인 불가다.

보행자가 원래 경로를 막으면 frozen dataclass OriginSnapshot에 원래 lane_id, map_hash, 전체 route hash/XY tuple, 당시 local_path XY tuple, 포착 stamp와 station을 불변 보존한다. 현재 local_path나 target lane ID가 변해도 이 snapshot은 덮어쓰지 않는다. route/map hash 변경 또는 clock rollback이면 maneuver epoch를 무효화하여 자동 진행하지 않는다.

NORMAL에서는 기존 local_path가 우선이다. 운영 기본 20m 경로를 수정하지 않고, local/global 경로가 위치/진행 방향에서 일치하는지 확인한 뒤 전역 연속 구간을 최소 40m 살펴 조기에 blocking을 평가한다. 이 lookahead가 없으면 20m 안에서 처음 발견한 장애물 앞에 24m 전환을 끝낼 수 없다. APF 계산에는 최대 80m preview만 전달해 기존 200m/point budget을 넘지 않게 했다. 실제 후보 horizon/전환 거리 부족은 거부한다.

## 3. 좌표 변환과 검증 수준

영상: u 오른쪽/v 아래, px. optical: x 오른쪽/y 아래/z 전방. base_link: x 전방/y 좌측/z 위. map: local ENU, XY 미터. 지도 원천 EPSG:32652, origin=(302459.942,4122635.537,0). 원천 Z 타원체고와 MORAI 높이 정합은 여전히 미검증이며, 후보는 map XY의 평면 진단이다.

기존 person_fusion.validate_calibration으로 K/optical 축/왜곡 지원 범위를 검사하고 base_from_camera의 rigid transform을 추가 검사한다. ray-plane 교차를 사용한다. lambda<=0, 지평선 근처 분모, 40m 밖, support 부족, 영상 frame/크기 불일치, source stamp/ground stamp 차이>.1s는 거부한다. 현재 지원 모델은 왜곡 0인 pinhole이다. 다른 왜곡 모델은 임의로 보정하지 않고 거부한다.

calibration과 ground plane 모두 verified/evidence/기간·최신성을 갖춰야 VERIFIED map 좌표가 생긴다. 그렇지 않으면 status=UNCALIBRATED이며 수학적으로 산출 가능한 candidate_base_points_m만 분리 제공할 수 있고 map_points_m은 비운다. stale/missing odom에서는 map 변환 자체를 확정하지 않는다. Fusion의 PLANE_ESTIMATED를 verified plane으로 승격하지 않는다.

합성 수치 테스트: K=(fx=fy=320,cx=320,cy=240), 카메라 높이 1m/수평, ground z=0에서 픽셀 (250,270)은 base=(10.6667,2.3333,0), map pose=(10,20,0)이면 map=(20.6667,22.3333)로 복원됨을 확인했다. 이는 수식/축 테스트이며 실제 K-City 거리 오차 검증이 아니다. 실제 센서 검증에서는 149회 전부 UNCALIBRATED였고 미터 경계를 실제 도로 경계로 사용하지 않았다.

이전 MORAI 파일의 640×480, focal 320, principal (320,240), 위치 (1.85,0,.98), pitch 8.55°는 명목 template에만 적었다. 현 차량 base 기준·축·피치·지면 정합을 검증한 값으로 취급하지 않는다. native CameraInfo의 zero intrinsics 문제도 기존 보고대로 남아 있다.

## 4. APF 좌우 후보와 검사

원래 local/global reference에서 경로를 막는 관측 track을 찾는다. confirmed stationary pedestrian, measurement/velocity valid, distance/velocity accuracy validated가 필요하다. MOVING/UNKNOWN/후보 정지 분류만으로 전환하지 않는다. 보행자의 소실을 경로가 비었다는 증거로 쓰지 않는다.

좌우 인접 ID와 permission 근거가 준비된 쪽마다 후보를 생성한다. 현재 위치/heading에서 목표 중심선의 위치/접선/곡률로 C2 5차 연결하고 이후 실제 target centerline을 유지한다. 초기 횡방향 smoothstep만 사용했을 때 곡선 폴리라인에서 조향률 초과가 발생하여 Cartesian endpoint 접선/곡률을 맞추는 연결로 보완했다. 이 과정에서도 원래 경로는 변경하지 않는다.

검사 항목:

- 기존 APF LIMIT에 따른 곡률, curvature jump<=.04, preview steering rate<=.3rad/s, 시작점/초기 heading/전방 진행.
- 차량 half length=2.9m, half width=1.4m, wheelbase=2.84m의 보수적 기존 APF 모델. 이 모델의 실제 차량 적용 근거도 별도로 verified여야 함.
- 기존 APF의 uncertainty/radius inflation과 전체 footprint의 road corridor·목표 corridor·permission region containment.
- 검증된 점유 coverage가 전체 후보 footprint를 포함하며 preview duration만큼 prediction horizon을 제공하는지.
- fusion track과 보행자 이외 occupancy track 모두의 관측 최신성, 속도, uncertainty 성장 및 시간에 따른 점유 충돌.

기존 APF 비용으로 feasible side를 선택하고 target lane ID를 고정한다. 기존 APF 출력 amplitude를 실제 목표 차로 폭으로 오인하지 않는다. 후보가 없으면 STOP 정지 후보다. 모두 sampled geometry 검사이며 continuous swept-volume 또는 실제 차량 동역학 보장은 아니다.

합성 직선 시퀀스의 전환 후보 최대 곡률=.04357/m, curvature jump=.00443/m, preview duration=20.29s로 구현된 검사를 통과했다. 합성 점유 horizon은 100s로 명시했다. 이 긴 예측을 실제 센서가 제공한다고 주장하지 않는다. 좌우가 모두 가능한 테스트에서는 장애물 편향에 대한 기존 APF 비용으로 오른쪽 후보를 선택했다. 곡선, 한쪽 차단, 전체 차단, 불충분 coverage/예측, 급격한 조향, 역방향, 짧은 horizon, 방향/연결 오류도 테스트했다.

## 5. 상태별 진입·유지·종료

| 상태 | 진입·유지 조건 | 종료 조건/출력 |
|---|---|---|
| NORMAL | 공통 근거 valid, 원래 local_path 검사 통과, 관련 blocking 없음 | 원래 local_path SHADOW 표시. stationary blocking 발견 시 snapshot 고정하고 AVOIDANCE_CHECK |
| AVOIDANCE_CHECK | 정지 보행자 blocking 관측, 아직 target 미선택 | 검사 중 명시적 정지 후보. 안전 후보가 있으면 LANE_CHANGE_OUT, 불가능 STOP, 근거 부족 UNKNOWN |
| LANE_CHANGE_OUT | target ID/허가/충돌/경계/곡률 검사 통과 | 매 평가 후보 재검증. target ID와 중심 오차<.35m/heading 오차<.08rad를 서로 다른 pose 3회, 최소 .3초 유지 시 ADJACENT_LANE_FOLLOW |
| ADJACENT_LANE_FOLLOW | 검증된 target centerline과 실제 차량 위치/ID 일치 | 실제 target centerline을 별도 유지. 후미 통과 및 복귀 검사 모두 통과하면 LANE_RETURN. 복귀만 거부되면 안전한 target follow 유지 |
| LANE_RETURN | 장애물 완전 통과와 원 차선 점유·역방향 permission·복귀 경로 검사 통과 | origin ID/중심/heading을 서로 다른 pose 3회 안정 확인하고 fresh local_path 검사 통과하면 NORMAL. 원래 local_path로 전환하는 SHADOW 결과 |
| STOP | 알려진 이동/불확실 blocker, 알려진 충돌, 허가/공간/경로 제약 등 | 경로 선택 없이 target_speed_mps=0의 정지 후보. 실제 명령 발행 없음. 후속 입력이 valid하면 모든 조건을 재검사 |
| UNKNOWN | 교정/차선/점유/시간/프레임/버전/입력 근거 부족 또는 불일치 | 선택 경로 비움+정지 후보. 원래 snapshot 보존. 신선한 근거가 복구되면 중단했던 phase를 재검증하며, route/clock epoch 무효화는 자동 해제하지 않음 |

모든 상태는 입력 source/receive age .5s, odom/lane/fusion/occupancy source 간 skew .1s 제한을 갖는다. 평가 중 입력이 만료되면 선택 경로를 비운다. disabled 전환도 UNKNOWN과 빈 선택 경로를 발행한다. 같은 odom stamp를 여러 heartbeat에서 본 것만으로 완료 횟수를 올리지 않는다.

복귀는 ego station-2.9m(후미)이 보존한 모든 blocker의 현재 station+radius+uncertainty+2m보다 앞서야 검토한다. 해당 blocker가 계속 신선하게 관측되어야 하며 움직이기 시작하거나 소실되면 STOP/UNKNOWN이다. APF 비용 감소, 화면 밖 소실, 차량 중심 통과만으로 복귀하지 않는다. return 후보는 현재 인접 차선 pose에서 불변 원래 route로 연결하고 원 차선의 점유/양방향 허가를 새로 검사한다.

## 6. 실제 K-City 검증과 합성 결과 구분

운영 노드의 최초 관측 15초(live_01): 150회 전부 UNKNOWN. 당시 /perception/pedestrian_fusion_diagnostics는 publisher=0, subscriber만 있었고 운영 차선 설치본에는 최신 lane_status 필드가 없었다. 운영 노드를 재시작하거나 교체하지 않았다.

이를 분리하기 위해 기존 최신 소스의 lane/YOLO/fusion을 별도 이름과 출력 remap으로 실행했다. 최종 기록 live_verified, 15초:

| 항목 | 결과 |
|---|---:|
| 독립 차선 raw / valid | 418 / 418 |
| YOLO 카메라 수신 / 추론 완료 | 455 / 53 |
| 카메라–LiDAR paired cloud | 53 |
| maneuver 평가 | 149 |
| UNKNOWN 정지 후보 | 149 |
| 실제 변경/유지/복귀 승인 | 0 |
| actuation_enabled 또는 approved=true | 0 |

Maneuver가 수신한 odom=691, local/global path 각각 298, lane 진단=562, fusion 진단=149(heartbeat/전송 타이밍 포함). 평가 처리시간 중앙값 8.58ms, p95 9.91ms, 최대 98.80ms. source inference/전체 센서 처리 지연과 다른 값이다.

지도 후보는 A219BS010380이었지만 verified lane ID는 null이고 이 링크의 좌우 인접 연결도 없었다. camera confidence 기준을 넘은 평가가 11회 있었지만 교정·지도 정합·추가 차선·점유·변경 허가가 없어 승인하지 않았다. fusion은 초기 3회 NOT_EVALUATED, 146회 CALIBRATION_UNVERIFIED. YOLO 상자는 최대 0개, track도 최대 0개였다. 따라서 실제 정지 보행자 blocking 및 완전 통과/복귀를 실증한 창이 아니다.

같은 시각의 sensor와 state 기록은 frames.jsonl에 있다. 단순 NO_DETECTIONS/empty tracks를 전체 공간이 비었다고 판단하지 않았고 별도 occupancy 근거가 없으면 차단했다. 소스 detector/ground-plane pairing이 실행됐다는 사실과 정합/거리/정지 분류가 검증됐다는 주장을 구분한다.

실제 저장 영상: 기존 speed_sign/traffic_light 자료의 곡선·교차로·횡단보도·화살표 등 12장을 다시 처리했다. REAL_SAVED_IMAGE_ONLY로 표시했고 동기화된 과거 odom/fusion/occupancy를 임의로 합성하지 않았다. 12장 모두 maneuver UNKNOWN이었다. 이는 이미지 단독의 근거 부족/오검출 방어 검증이며 전체 maneuver 성공률이 아니다. 기존 영상의 연석·횡단/화살표 경계 오인식은 여전히 남아 있다.

합성: NORMAL → AVOIDANCE_CHECK → LANE_CHANGE_OUT → ADJACENT_LANE_FOLLOW → LANE_RETURN → NORMAL 전체 시퀀스와 STOP/UNKNOWN 부정 시나리오를 검증했다. synthetic_sequence.jsonl은 의도적으로 주어진 pose를 사용하며 MORAI 주행 또는 차량 동역학 시뮬레이션이 아니다. approved=false를 합성에서도 유지한다.

## 7. RViz 및 별도 디버그

rviz/lane_maneuver_shadow.rviz를 수동으로 열 수 있다. 기존 RViz나 운영 노드는 이 작업에서 변경/재시작하지 않았다. Fixed Frame=map, /shadow/lane_maneuver/markers의 MarkerArray를 켜면 경로·상태·current/target/origin/좌우 ID·거부 사유를 볼 수 있다.

색상: 원래 reference 회색, 선택 후보 초록, 좌 후보 주황, 우 후보 적색, 인접 follow 파랑, 복귀 보라. 거부된 좌우 후보도 검토용으로 보일 수 있으므로 status를 함께 본다. marker lifetime=.5s이고 빈 경로는 DELETE로 지운다. 선택 경로가 없는 UNKNOWN은 텍스트로 정지 후보를 표시한다. /selected 등의 Path 토픽도 제공하지만 Path display는 TTL이 없어 기본 비활성으로 해 두었다. 오래된 Path display를 새 유효 결과로 해석하지 않는다.

- 실제 기록 debug.png: live_verified(또는 live_sensor_final) 기록을 render_lane_maneuver_record.py로 렌더링. 실제 local path와 UNKNOWN 사유.
- 합성 synthetic_paths.png: 전환·인접 유지·복귀를 서로 다른 색으로 표시. SYNTHETIC를 명시.
- 실시간 source/lane_debug/compressed: 기존 차선 source debug. map XY와 픽셀 geometry를 같은 좌표로 겹쳐 그리지 않는다.

기본 독립 adapter는 enabled=false다. 소스 실행 예시(컨테이너, 새 output 경로 필요):

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:/workspace/ros2_ws/src/edgenode_planning:$PYTHONPATH
/opt/rf-inference/bin/python /workspace/tools/perception/run_lane_maneuver_sensor_shadow.py --duration 15 --output /workspace/local_data/lane_maneuver_shadow/new_live_run
```

이 도구는 기존 운영 노드에 start/stop/restart/parameter 명령을 보내지 않는다. 자체 생성한 네 노드만 한시적으로 실행하고 종료한다. 발행 토픽을 검사해 /shadow 밖의 사용자 출력이 있으면 실행을 차단한다. /rosout, /parameter_events는 ROS 기본 예외다. GUI 실행은 하지 않았다.

기존 입력만 관측하려면 run_lane_maneuver_shadow.py를 사용한다. 설치가 필요한 환경을 위해 entry point와 opt-in launch도 추가했지만 기존 운영 install은 rebuild/교체하지 않았다. 새 adapter만 python -m edgenode_perception.lane_maneuver_shadow_node --ros-args -p enabled:=true -p map_dir:=... 로 실행할 수도 있다. launch는 disabled 기본값이며 Control/Planning/Localization 노드를 실행하지 않는다.

## 8. 입력 근거 계약·수정 파일·테스트

검증 근거는 config/lane_maneuver_*.example.json에 형태를 제공했다. 모두 TEMPLATE_UNVERIFIED, verified=false, 빈 근거/만료 시각 0으로 두어 live adapter가 승인 근거로 읽지 않는다. 실제 검증 후 REAL_REVIEWED provenance 및 독립 근거가 있어야 한다. 파일의 플래그만 바꾼 것은 물리 검증이 아니다. synthetic 파일을 live 근거로 수용하지 않는다.

- evidence_path: map hash/정합·유효기간, reviewed road/corridor 경계·polygon, 차량 모델, 출발/복귀 각각의 허가 구역.
- camera_calibration_path: schema=1, K/distortion/optical axis/base_from_camera, image size/frame, 검증 근거/기간.
- /shadow/lane_maneuver/occupancy: REAL_REVIEWED provenance, stamp_s, map frame/hash, verified/evidence, coverage_polygon_m, prediction_horizon_s, 전체 점유 track 및 verified ground_plane. 보행자 이외 차량/도로 점유도 포함해야 한다.
- track: id, observed_map_xy_m, radius_m, uncertainty_m, age_s, measurement_valid, velocity_valid, map_velocity_mps, uncertainty_growth_mps. Blocking pedestrian에는 pedestrian=true, distance/velocity accuracy 검증과 STATIONARY 분류가 추가로 필요하다.

추가/수정 파일:

- 신규 모듈: edgenode_perception/lane_maneuver_context.py, lane_maneuver_shadow.py, lane_maneuver_shadow_node.py.
- 신규 테스트: test/test_lane_maneuver_shadow.py, test/test_lane_maneuver_shadow_node.py, test/lane_maneuver_fixtures.py(합성 데이터 전용).
- 신규 도구: tools/perception/run_lane_maneuver_shadow.py, run_lane_maneuver_sensor_shadow.py, evaluate_lane_maneuver_shadow.py, render_lane_maneuver_record.py.
- 신규 설정: config/lane_maneuver_shadow.yaml, lane_maneuver_camera.example.json, lane_maneuver_evidence.example.json, lane_maneuver_occupancy.example.json.
- 신규 launch/RViz: launch/lane_maneuver_shadow.launch.py, rviz/lane_maneuver_shadow.rviz.
- 패키징: setup.py에 새 executable/JSON data 설치 추가, package.xml에 Planning 재사용 및 visualization_msgs 의존성 추가. 기존 항목/사용자 변경 보존.
- 이 문서.

테스트: 신규 상태/adapter 테스트 30개와 기존 차선/APF/person fusion·node/postprocess/LiDAR 회귀 107개, 총 137개. 테스트에서는 clear/blocked/양측 ranking/곡선/급조향/역진행/permission 및 coverage 부족/원래 경로 불변/짧은 local path와 전역 continuation/실종·움직임·후미 거리/복귀 phase 보존/반복 stamp/시각 rollback/route 교체/NaN/비활성 전환/표시 만료/발행 토픽 격리 등을 확인했다. 물리적 안전 인증 테스트는 아니다.

검증 산출물은 local_data/lane_maneuver_shadow 아래:
- protected_hashes.json, protected_check.json: 보호 소스 hash 대조.
- tests.xml: 전체 회귀 JUnit 결과.
- live_01: 운영 토픽만 관측한 초기 창.
- live_verified: 최신 lane/YOLO/fusion을 격리 실행한 최종 15초 창.
- evaluation_verified: 합성 시퀀스와 실제 영상 단독 12장 replay를 분리한 JSON/그림.

## 9. 실제 제어 연결 전 남은 작업

1. 현재 카메라/base 축·K·높이·피치·ground plane과 map XY 정합을 실제 참조점으로 검증하고 거리 오차를 정량화해야 한다.
2. 실제 차선 경계 도형, 변경 허용 구역/방향·차종·표시 제약 및 인접 차선 association 검증이 필요하다. 현재 위치 링크에 인접 연결이 없다는 상태를 임의로 우회하지 않는다.
3. 모든 차량/장애물과 검증된 free-space coverage, 예측 horizon/uncertainty를 제공하는 occupancy 공급원이 필요하다. 지금은 입력 계약/거부 검사는 구현했으나 검증된 실제 공급원은 없다. 보행자 detector만으로 빈 공간을 증명할 수 없다.
4. 거리/속도/정지 분류의 기존 validation 근거를 확보해야 한다. 실제 정지 보행자가 경로를 막는 장면과 안전한 복귀 점유의 동기화 시퀀스를 확보해야 한다. 이번 실제 창에는 보행자가 없었다.
5. 실제 차량 모델/한계/preview 속도 및 continuous swept-volume·동적 traffic 안전성을 검증해야 한다. 현재의 sampled C2/constant velocity envelope는 제한된 검사다.
6. 곡선·교차로·횡단보도에서 경계 의미 오인식·가림·연속 추적을 사람 라벨로 검증하고, 장시간 데이터 지연/TF/route reset/여러 장애물 시나리오를 확대해야 한다.
7. 위 근거를 갖춘 뒤에도 별도의 통합 검토가 필요하다. 이 구현에는 Control 연결/조향·속도·제동 명령 경로가 없으며 APF 반발력 직결 경로도 없다.
