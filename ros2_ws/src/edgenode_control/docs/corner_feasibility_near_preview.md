# 실제 K-City 급코너와 직선 판별 후보 검증

2026-11-08. 근거 기록: `20261108T005044_673294Z`, 이전 분석 `observe_review_20261108/analysis_ko.md`.
운영 노드/주행/실행 파라미터는 변경하지 않았다. 기존 팀 코드의 진행률/경유지/자동 재탐색,
PID, steering_sign=-1, 2m, Watchdog, 코너 감속, 주행 시간 제한을 유지했다.

## 결론

직선 판별을 감속 예측과 분리하는 후보와 곡률 한계 감지/정지 후보를 구현했다.
**실제 경로 추종 성능의 개선은 입증하지 못했으므로 모두 기본 비활성이다.**
기존 `straight_lookahead_enabled=true`, `straight_use_spatial_curvature=false`는 유지한다.
추가한 `straight_use_near_curvature=false`, `path_feasibility_guard_enabled=false`는
실제 MORAI 응답과 차량 사양을 확인하기 전 활성화하지 않는다.
현재 문제 코너를 안전하게 우회하는 새 경로가 생성됐다는 뜻이 아니다.

## 급코너 기하와 차량 한계

- A219BS010649는 방향성 링크14점/29.563m. 최대 인접 방향 변화25.338도.
- 원본 점의 국소 곡률 약0.215~0.239/m. 고정1m 재표본 화면에서는
  arc278~281m에 연속 초과가 있으며 최대0.29656/m이다. 샘플 방법이 다른 수치다.
- 설정 휠베이스2.84m, full wheel angle약35도, 명령 제한0.7으로 유효각24.5도.
  운동학적 상한tan(24.5도)/2.84=0.16047/m, 최소반경6.232m.
- 실제 포화 구간의 MORAI 휠각도24.5도다. source시각을 맞춘120개 실측에서
  v/|yaw_rate| 반경중앙6.652m(6.326~6.805m). 이것은 차체 기준점의 궤적 반경이다.
  동역학·슬립·기준점 차이가 있으므로 이 값에서 실제 axle wheelbase를 확정할 수 없다.
  차량 VehicleSpec/실제 휠베이스는 독립적으로 확인하지 못했다.
- 같은 증거가 경로/현재 조향 한계의 불일치 가능성을 지지한다. Pure Pursuit의
  부호를 반전하거나 조향 상한을 늘려 해결할 근거는 없다. 제어 오차가 커지는 동안
  출구 목표 속도가 회복되는 현상도 있지만, 우선 경로의 물리적 정합성을 해결해야 한다.

## 경로를 임의로 이동하지 않은 이유와 설계

원본 지도에 B2_SURFACELINEMARK가 있지만, 기존 표준라이브러리 DBF 파서로
해당 링크를 R_linkID/L_linkID에 연결한 레코드는0개였다. 물리적 경계가 없다는 뜻은 아니다.
현재 Planning MGeo subset에는 도로/차선 corridor와 차량 footprint 검증이 없다.
따라서 smoothing으로 코너를 크게 벌리거나 링크 밖으로 이동시키지 않았다.
원본 MGeo/894m 경로/경유지/Dijkstra의 링크 선택도 바꾸지 않았다.

안전한 경로 생성의 다음 설계는 차선 polygon과 차량 footprint를 확보한 뒤
접선·곡률 연속 경로를 만들고, 전체 footprint가 corridor 안에 있고 곡률이 검증된
차량 상한 안에 들어가는지 검사하는 것이다. 실패 시 기존 경로 보존/주행 차단이 필요하다.
연결되지 않은 링크의 직선 접합이나 단순 속도 저하만으로 기하 한계를 우회하지 않는다.

## 구현한 곡률 보호 후보

Planning은 원본 경로의 위치를 변경하지 않고 fixed arc 1m/3m/5m 곡률 증거를
`steering_geometry_json` 문자열로 기존 corner profile에 추가한다.
Control은 자신의 휠베이스/최대각/정규화 제한을 사용해 한계를 계산한다.
2개 이상 연속1m 샘플에서 같은 방향의 한계 초과가 있으면 추종 불가능 후보로 분류한다.
단일 digitization spike는 이 보호 조건을 발동시키지 않는다.

후보의 검사 거리는 max(5, v×1초+v²/(2×1.5)+5)m이며 profile 나이의 전진량도 반영한다.
이는 기존 corner envelope를 대체하지 않는다. 이 제동 가정 자체의 MORAI 검증은 남아 있다.
source/receive0.6초·frame·샘플간격/범위·유한수 검사에 실패하면 UNKNOWN이다.
활성화했을 때 INFEASIBLE 또는 UNKNOWN이면 기존 publish_safe_stop()과 PID reset을 호출하고
stop latch를 유지한다. 유효한 입력 상태에서 명시적인 목표0을 관측하기 전에는
하나의 정상 샘플만으로 주행을 재허용하지 않는다.
기본 비활성에서는 명령을 바꾸지 않고 진단 snapshot 및 상태 변화 로그만 남긴다.
`PATH_CURVATURE_INFEASIBLE` 로그에 guard_enabled가 함께 기록된다.
이 기능이 자동으로 Planning enable_drive를 변경하는 것은 아니다.

실제 기록 backtest에서는 t98.251초,현재 arc270.601m에서7.399m 앞의 한계 초과를
처음 검출했다. 실제 포화 시작101.683초보다 앞선다. 이후143개 스냅샷이 해당됐다.
이는 **감지 검증이며 실제 제동 거리/정지 성공 검증은 아니다.**

## 근거리 직선 판별 후보

제동 envelope는 기존1m 원본 기반/전방100m/횡가속·감속·slew를 그대로 유지한다.
조향 직선 판별만 원본 경로에서5m 간격의 signed curvature를 사용한다.
필요 전방 지지는 max(20,3×v+후보Ld+5)m이며, profile age 전진량과5m 곡률 support를 추가한다.
로컬5m 곡률도 함께 검사한다. 공간 곡률 임계값0.002/m, 위치0.25m, 방향3도,
1초 안정 진입·1m/s 확장 성장·10m 상한은 기존과 같다.
조건 불충족/코너 진입/센서 이상/오차 증가 시 필터 지연 없이 기본Ld로 복귀한다.
조향 LPF/deadband/변화율 제한은 추가하지 않았다.

3m 근거리 후보는 실제 입력에서 안정 시간이 부족해 확장이0%였다.
5m 후보의 동일 입력 재생 결과:

|지표|기존|근거리5m 후보|
|---|---:|---:|
|Lookahead 확장|0%|2.395% (63/2630)|
|조향 방향 전환|49|47|
|정규화 조향 RMS|0.2719211|0.2719300|
|포화 샘플 / 명목시간|151 / 5.033초|151 / 5.033초|
|source 기준 최대 조향 변화율|4.1485/s|4.1485/s|

기존 알고리즘의 기록 명령 재현 최대오차는0이다. 기록 위치를 고정한 반사실 재생이므로
후보의 실제 횡오차·실속도·회복시간은 계산할 수 없다. 관측 RMS0.159481m/최대1.006350m,
목표평균9.9719/GPS평균9.7333km/h를 후보 개선치로 보고하지 않는다.

## 모델 기반 비교와 적용 보류 근거

일반 경로7종×초기조건3종=21쌍. 사전 오차/포화/회복 허용 검사는21/21 통과했으나
별도의 직선 조향 RMS 개선 조건은 실패하여 eligible_for_limited_default=false,
검증 실행기는 의도적으로 exit2를 반환했다(실행 오류가 아니라 적용 거부 판정).
기하·위치 고정 재생과 실제 피드백 모델을 혼동하지 않는다.

실제 MGeo의 연속 구간과 기록 초기pose를 쓴 bicycle 모델 비교:

|지표|기존|근거리5m 후보|
|---|---:|---:|
|전체 횡오차 RMS|0.121301m|0.121527m|
|코너 횡오차 RMS|0.115852m|0.116114m|
|코너 최대/출구 오차|0.855020m|0.855936m|
|코너 진입 최대 오차|0.143677m|0.142529m|
|직선 조향 RMS|0.177228|0.177130|
|코너 방향 전환|112|116|
|포화 횟수 / 최장|3회 / 3.50초|3회 / 3.50초|
|포화 총명목시간|4.633초|4.633초|
|코너 안에서 확장한 step|0|0|
|전체 확장률|0%|1.968%|
|목표/모델 속도 최고|27.1697/22.7520km/h|27.1697/22.7520km/h|

종료 후 회복시간은 [0.60,0.33,1.20,3.63,미확인]초에서
[0.60,0.33,1.17,3.63,미확인]초로 변했다. 마지막 코너의 회복은 모델 종료까지
확인되지 않아 완전한 회복 검증을 통과하지 못했다. 작은 오차 증가는 단독으로
명백한 실차 악화를 뜻하지 않지만, 진동/포화 문제의 충분한 개선도 없다.
따라서 새 후보를 기본 활성화하지 않는다. 모델은 합성pose 노이즈·이상적 속도 추종·
가정한 actuator 지연을 사용하며 실제 MORAI 물리 응답 재현을 보장하지 않는다.

## 이번에 변경한 파일

- Planning: steering_geometry.py(신규), corner_speed_planner.py(증거 추가, 감속 불변),
  test_steering_geometry.py(신규).
- Control: path_feasibility.py(신규), straight_lookahead.py, control_node.py,
  tracking_diagnostics.py, config/control.yaml(신규 후보false),
  test_path_feasibility.py(신규), test_straight_lookahead.py, test_control_node.py.
- 오프라인 도구: audit_corner_feasibility.py/evaluate_corner_preview.py(신규),
  compare_straight_lookahead.py(실제 초기pose/추가 성능지표),
  validate_straight_lookahead.py(near 후보 비교 지원), 본 문서.

## 검증과 실제 적용

전체 회귀722 passed,521 subtests passed. 마지막 경고로그 추가 이후 Control 관련
78 passed,55 subtests passed. Planning·Control colcon build 성공.
기존 Planning setuptools tests_require 경고는 남아 있으나 빌드 실패는 아니다.
모의 테스트는 ROS_DOMAIN_ID193/LOCALHOST_ONLY로 운영 환경과 분리했다.

새 코드 적용에는 운영자가 정지 상태에서 계획하는 Planning·Control 재시작이 필요하다.
이번에는 재시작하지 않았으며, 실행 중 3600초 등 사용자 override도 변경하지 않았다.
적용 후에도 후보false로 증거만 수집하는 것이 현재 판정이다.
차량 VehicleSpec, 좌우 차선/corridor, footprint를 먼저 확보하고 보호 기능의 제동 거리부터
사용자 감독하에 별도로 검증해야 한다. 실제 주행 활성화 명령은 여기서 제공/실행하지 않는다.

분석 산출물은 Git 제외된 local_data/drive_diagnostics/corner_near_preview_20261108/ 아래에 있다.
geometry_audit/audit.json, final_recorded_comparison/comparison.json 및CSV,
model_5m_comparison/validation.json이 최종 근거다.
