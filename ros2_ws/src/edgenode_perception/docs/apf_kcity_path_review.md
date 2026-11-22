# K-City 실제 경로 APF 재평가 — 2026-11-10

동일 112건으로 원본 polyline, 연속 진단 경로, 근접 반발력, 복귀 길이를 분리 평가했다. 평활화와 반발력 수정을 구현했지만 **현재 기록의 안전 기준을 모두 만족한 회피 후보는 없다**. 관측된 연속 경로가 부족해 실제 기록은 STOP을 유지했다. 안전 기준을 낮추거나 기록 밖 경로를 임의로 추가하지 않았다.

원본 local_path는 변경하지 않았다. SHADOW_ONLY, approved=false, actuation_enabled=false 유지. 실제 차량/시뮬레이터 제어 연결, 운영 노드 수정·재시작, Pure Pursuit/PID·YOLO·LiDAR·차선 인식 변경은 없다.

## 1. 112건의 정확한 분류와 거부 원인

기존의 “112건 모두 후보 거부”는 생성 결과와 운행 승인 거부를 섞은 표현이었다. APF 생성기를 분리한 정확한 분류는 다음과 같다.

| 프레임 종류 | 수 | 의미 |
|---|---:|---|
| 좌우 후보 생성 후 거부 | 99 | 좌 99+우 99=198개 후보가 실제 기하 검사에 실패 |
| MOVING_OR_UNCERTAIN_BLOCKER | 5 | 운동 상태를 확인할 수 없어 후보 미생성. 실제 이동 보행자라고 확정한 것은 아님 |
| REFERENCE_ONLY_SHADOW | 8 | 관측 blocking 없이 참조 경로 기하만 반환. 회피 성공/검증된 free-space를 뜻하지 않음 |

112건의 실제 회피 선택=0, 실제 운행 승인=0이다. 기록의 거리/운동/정합 정확도는 여전히 UNKNOWN이며, 이를 합성 stationary label로 덮어쓰지 않았다.

원본 입력은 local_data/apf_independent/evaluation_final/recorded.jsonl이다. SHA256=4b54da7a37d28cc83e397006ff3e7532b6f13f3d6fc98d458086b3cf3909f2fd. 그 원천 events.jsonl SHA256은 477938089ffdb25cfdb8ae8019ba2ebb92e7b53ff665ab75c80b57074fe20725다. path/track/uncertainty/motion/stamp를 같은 값으로 재평가했다.

핵심 원인은 두 가지다. 원본 polyline의 미분/normal 변화가 큰 offset에서 증폭되며, 이를 줄인 뒤에도 6.58m 안에 4m 횡이동을 되돌려야 해서 곡률 제한을 넘는다. 근접 potential의 flat gradient는 별도 결함이며, 수정해도 이 데이터의 길이 제약을 없애지는 못한다.

## 2. 원본 경로와 실제 도로 곡률 구분

112건의 경로 좌표는 모두 동일하다. 원천 로그에도 /planning/local_path 239개가 같은 경로이고 /planning/global_path 기록은 없다.

| 항목 | 값 |
|---|---:|
| 길이 / 점 수 | 20.000m / 22점 |
| 점 간격 최소 / 중앙 / 최대 | .016643 / 1.029078 / 1.499958m |
| 기존 최대 이산 곡률 | .1777703/m |
| 최대 피크 station / map XY | 16.41791m / (22.477866,1115.505696) |
| 해당 signed 곡률 | -.1777703/m |
| 다른 제한 초과 위치 | station 11.14428m, map (19.931715,1110.887891), +.163052/m |
| 기존 곡률 제한 | .1604669/m |

짧은 1.66cm 구간과 불균일 점 간격이 존재하지만 최대 피크가 그 짧은 구간에서 발생한 것은 아니다. 미세한 heading 변화가 있는 polyline vertex들을 선형 보간 후 차분하는 표현 자체가 문제다.

| 요청 샘플 간격 m | 원본 선형 보간 최대 곡률 /m | 연속 곡선 차분 최대 /m | 연속 곡선 해석 미분 최대 /m |
|---:|---:|---:|---:|
| .2 | .099979 | .00023147 | .00024030 |
| .1 | .177770 | .00023586 | .00024030 |
| .05 | .334881 | .00023807 | .00024030 |
| .025 | .611787 | .00023918 | .00024030 |

실제 사용 간격은 길이/정수 샘플 수이므로 요청값 이하로 약간 다르다. 원본은 해상도를 높이면 피크가 증가한다. 연속 진단 곡선의 차분은 해석 미분에 수렴한다. 원본 3점 circumcircle 추정의 최대도 .306673/m여서, 다른 계산식을 골라 원본을 억지로 통과시킨 것이 아니다.

polyline vertex의 곡률은 물리 도로의 매끄러운 곡률 측정값이 아니다. 이 결과는 .17777이 안정적인 도로 참값이 아니라는 근거다. 그러나 실제 도로 ground truth가 없어 .0002403도 참값으로 승인할 수 없다. 지도 정합/교정 문제를 APF 수학 평가와 분리하되, 그 근거가 없다는 사실은 유지했다.

## 3. 연속 진단 경로와 충돌 검사

ContinuousReference는 원래 station을 매개변수로 한 C2 cubic B-spline을 별도로 만든다. 큰 map 좌표를 원점으로 이동해 계산하고, 양 끝점은 원본 위치에 고정한다. 경로 밖 평가/접선 외삽은 금지한다. SciPy 1.8.0 환경에서 검증했다.

허용 이탈 budget=.03m이며 실제 0.025m grid 검사 최대 이탈은 **.0102939m(10.29mm)**였다. 이는 촘촘한 표본 검사이며 전 구간에 대한 해석적 허용 오차 인증이 아니다. fit은 입력 경로를 덮어쓰지 않는다. 미분 시 매개변수가 정확한 arc length라고 가정하지 않고 |r'|^3 분모를 사용한다.

최종 후보는 기존 .1m 수준의 곡률·jump·회전 직사각형 이격 검사를 그대로 거친다. 독립 circumcircle 추정도 확인하여 더 작게 나오는 추정치만 선택하지 않는다. 참조 경로만 반환되는 branch도 차량 전체 폭으로 다시 검사한다. 기존 relevance band=1.3m와 검사 half width=1.4m 사이에서 grazing 장애물이 빠지는 경우도 STOP 테스트를 추가했다.

평활화가 항상 이격을 증가시키지는 않았다. 같은 4m 후보와 비교하면 99개는 이격이 최대 약 3.67mm 늘었고, 다른 99개는 최대 약 3.71mm 줄었다. 모든 개선 후보의 최소 이격은 +.19946m로 기존 팽창 장애물/차체 검사상 양수였다. 하지만 곡률 검사가 실패해 아무 후보도 통과시키지 않았다. 평활화로 위험이 일반적으로 줄었다거나 실제 도로 밖으로 나가지 않는다고 주장하지 않는다.

## 4. 복귀 구간과 필요한 거리

원래 path station 기준 장애물은 약 13.42m에 있다. baseline의 .01m 이상 횡이탈 시작 station은 1.194m(장애물까지 중앙값 12.229m), 기존/개선 4m 진단 후보는 .896m(장애물까지 중앙값 12.528m)다.

장애물 중심 station 이후 기록 끝까지의 길이는 6.549–6.614m, 중앙값 6.577m다. 이 구간은 후미가 이미 완전히 장애물을 지난 뒤의 길이가 아니다. 후미 여유를 요구하면 실제 복귀에 쓸 수 있는 구간은 더 짧다.

quintic S(u)=10u^3-15u^4+6u^5를 이용한 직선 횡이동 복귀 계열에서 a와 L에 대한 곡률을 수치 계산하고 제한 내 최소 L을 탐색했다.

```
y'  = a/L * 30u^2(1-u)^2
y'' = a/L^2 * 60u(1-u)(1-2u)
k   = y'' / (1+y'^2)^(3/2)
```

개선 후보 진폭 a=4m, 기준 곡선 곡률을 감안한 예산에서는 최소 복귀 길이가 **약 11.4507m**다. 같은 계열의 최소 접근 길이도 약 11.45m다. 3m 진폭이어도 약 10.01m가 필요하다. 이 값은 해당 quintic 계열의 수치 최솟값이며 모든 가능한 회피 경로의 전역 최소 거리 증명은 아니다. 실제 후보는 별도 full-footprint 검사도 통과해야 한다.

차량 전후/팽창 반경까지 포함하여 완전한 lateral 유지 구간을 보수적으로 따로 둔다면 2*(2.9+R+.1)m가 필요하다. 현재 기록의 R에 따라 약 8.3–9.0m다. 기존 compact APF bump에는 별도 평탄 유지 구간이 없으며, 이 보수적 유지 구간 요구를 추가하면 길이 조건은 더 어려워진다. 해당 값을 “현재 후보에 이미 구현된 일정 차선 유지”로 보고하지 않는다. 기존 차선 변경 상태기계도 이번 작업에서 바꾸지 않았다.

실제 source에는 같은 20m local path만 있고 더 긴 recorded reference가 없다. 전방 약 24.9m까지의 경로를 접선으로 외삽하거나 현재 지도에서 임의로 붙이지 않았다. actual extension_applied=0이고 길이 부족 198개를 명시적으로 기록했다.

관측 연장 API는 기존 점들의 정확한 prefix, 같은 route version, frame=map, 명시적 recorded/synthetic reference 근거가 있어야 한다. 원본 배열은 그대로 보존하며 연장된 reference를 따로 만든다. 이 API도 도로 free-space를 승인하지 않는다. 명시적인 20→60m 합성 reference 연장에서는 기하 후보를 확인했으나, 그것은 실제 112건에 붙인 미래 경로가 아니다. 연장 후 복귀 대상은 원래 route의 관측된 continuation이며, 원래 20m endpoint를 새로 쓴 것이 아니다.

## 5. 근접 반발력 수정 결과

기존 d=max(rho,.15)는 rho<=.15에서 potential을 상수로 만들어 기울기가 0이었다. 기존 계산은 보존된 기준선이고 새 진단 profile에는 다음 C1 연속식을 적용했다.

```
epsilon=.15, reach=5, gain=50
U0 = .5*gain*(1/epsilon-1/reach)^2
Fcap = gain*(1/epsilon-1/reach)/epsilon^2 = 14370.37037
rho>=epsilon: 기존 potential/force와 동일
rho<epsilon : U=U0+Fcap*(epsilon-rho), |F|=Fcap
```

이제 가까워질수록 potential은 증가하고 반발 크기는 cap에서 유지되어 감소하지 않는다. 경계에서 energy와 1차 미분은 연속이며 값이 유한하다. 단위는 임의 potential 단위로 Newton이 아니다. 힘을 조향에 직접 적용하지 않는다.

합성 R=1.25m에서 중심 거리 1m의 기존 힘은 0이었고 새 진단 크기는 14370.37이다. 힘을 무한대로 키운 것이 아니라 기존 epsilon 경계의 크기로 제한했다. 경계 밖에서는 기존 함수와 일치하며 근접/원거리 수치 미분으로 -grad U를 검증했다.

정확한 중심 겹침에서는 radial 방향이 정의되지 않는다. field_probe는 vector/magnitude를 None, direction_valid=false와 STOP으로 표시한다. 내부 수치 subgradient 0을 안전하거나 회피 불필요하다는 의미로 사용하지 않는다. potential은 중심까지 계속 증가한다. 차량 초기 외곽이 장애물과 겹치면 INITIAL_FOOTPRINT_COLLISION으로 경로 생성을 중지한다.

실제 112건에서는 old/stable field 모두 후보 진폭이 이미 4m bound에 도달해 선택된 후보 좌표가 같았다. 반발력 수정이 실제 기록의 승인 수를 증가시켰다고 주장하지 않는다. 더 강한 반발력은 짧은 복귀 거리와 곡률 한계를 해결하지 못한다.

새 힘과 곡선은 독립 generate_continuous에서 사용한다. 기존 generate/generate_diagnostic와 운영 호출자는 자동 전환하지 않았다. apf_shadow.py에는 기본 동작을 바꾸지 않는 reference/field callback 주입점만 추가했다. 동일 112건에서 수정 전 baseline과 경로 최대 차이=0m, 선택/거부 사유 모두 같았다.

## 6. 개선 전후 실제 기록 결과

모든 행은 **같은 실제 입력**이며 실제 거리/정지 분류는 UNKNOWN이다. 표의 통과는 기하 검사 통과를 뜻하고, actual approved는 모든 경우 0이다.

| 평가 | 좌/우 생성 | 기하 통과/거부 | 전체 최악 이격 m | 최대 곡률 /m | 후보별 최대 곡률 중앙값 /m |
|---|---|---|---:|---:|---:|
| 기존 baseline 2m | 99/99 | 0/198 | -1.3806 | .5617 | .4898 |
| 이전 독립 진단 4m | 99/99 | 0/198 | +.1958 | 1.9228 | 1.4047 |
| 연속 곡선+기존 힘 4m | 99/99 | 0/198 | +.1995 | .4381 | .4347 |
| 연속 곡선+안정 힘+길이 검사 | 99/99 | 0/198 | +.1995 | .4381 | .4347 |

| 후보 거부 사유 | baseline | 이전 4m | 최종 개선 |
|---|---:|---:|---:|
| 충돌/안전거리 겹침 | 198 | 0 | 0 |
| STEERING_LIMIT | 198 | 198 | 198 |
| CURVATURE_DISCONTINUITY | 198 | 198 | 198 |
| INSUFFICIENT_RETURN_LENGTH | 별도 미기록 | 별도 미기록 | 198 |
| ROAD_AND_PERCEPTION_UNVERIFIED | 198 | 198 | 198 |

사유는 중복되므로 행 합계를 서로 다른 후보 수로 해석하지 않는다. 최종 curvature jump 중앙값=.07264/m, 최대=.07357/m로 기준 .04/m보다 높다. 최소 안전 이격은 모두 양수지만, 곡률 .4381/m는 기준 .16047/m보다 높으므로 최종 기준 충족은 아니다. 경로 끝점 복귀 위치는 원래 끝점과 일치해도 그 과정이 안전하지 않으면 허용하지 않는다.

초기 후보가 생긴 99프레임은 최종 STOP, 불확실 장애물 5프레임도 STOP이다. 8프레임의 참조 경로만 반환하는 결과 역시 도로 운행 승인이 아니다. 실제 안전 회피 경로 확보 목표는 현 기록에서는 달성하지 못했다.

합성 결과는 synthetic.jsonl에 별도 저장했다. 충분히 긴 직선/곡선에서는 우회·복귀 후보를 얻었고, 가까운 초기 충돌 및 짧은 복귀에서는 STOP이었다. 명시적인 합성 관측 연장 케이스도 통과했지만 실제 K-City 결과에 포함하지 않았다. 새 실제 보행자 주행 시험은 수행하지 않았다.

## 7. 시각화·파일·테스트

local_data/apf_path_review/verified/:

- reference_curvature.png/.svg: 원본 점·진단 곡선(측면은 cm), 초과 station과 곡률 비교. 진단 곡선은 도로 ground truth가 아님을 표시.
- recorded_candidates.png/.svg: 같은 실제 프레임의 baseline/이전 4m/최종 후보, 장애물 팽창 반경, 곡률 초과·충돌 위치와 복귀 구간. 사선 영역은 기록이 없는 구간이며 안전한 도로가 아님.
- stable_force.png/.svg: 근접 힘/에너지 전후 비교(합성).
- return_length.png/.svg: 진폭별 quintic 복귀 거리와 기록의 6.55–6.61m 비교.
- frames.jsonl: 프레임별 원본·진단 좌표, 간격, 해상도별 곡률, 초과 map 위치·station, 충돌 위치, 이격 변화, 시작 거리, 최소 복귀 길이, 모든 profile의 선택/거부.
- candidates.csv, summary.json, force_distance.json, baseline_equivalence.json.

루트의 coverage_audit.json은 원천 239개 local_path/단일 geometry/전역 경로 0개를 확인한다. synthetic.jsonl은 별도의 합성 입력이다. tests.xml과 protected_check.json도 보존했다.

수정 파일:

- 신규 edgenode_perception/apf_path_diagnostics.py: C2 reference, 안정 force, 초기 충돌 STOP, 최소 거리, 명시적 관측 연장.
- apf_shadow.py: private 생성기에 기본값이 같은 callback 두 개 추가. 기존 APF 계산/검사 재사용.
- 신규 tools/perception/review_apf_kcity_path.py, plot_apf_path_review.py.
- 신규 test/test_apf_path_diagnostics.py.
- package.xml: python3-scipy 의존성 추가.
- 이 보고서.

테스트 **168 passed**(신규 18+기존 150). 고정 끝점·원본 불변·외삽 금지·알려진 원 곡률·근접 단조성/수치 미분·겹침 STOP·폭 검사·거리 증가·허가 없는 연장 거부·합성 연장·기존 APF/차선 변경 상태기계/인식 회귀를 검증했다. 비교 baseline 112건의 최대 좌표 차이 0m. 보호 대상 149개 소스 hash 변경 0개. 운영 노드나 제어 설치본은 교체하지 않았다.

재현(컨테이너, 새 output 경로):

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:/workspace/ros2_ws/src/edgenode_planning:$PYTHONPATH
/usr/bin/python3 /workspace/tools/perception/review_apf_kcity_path.py --records /workspace/local_data/apf_independent/evaluation_final/recorded.jsonl --output /workspace/local_data/apf_path_review/new_review --baseline /workspace/local_data/apf_path_review/apf_before.py
/usr/bin/python3 /workspace/tools/perception/plot_apf_path_review.py --review /workspace/local_data/apf_path_review/new_review
```

이 작업의 실행은 offline 수학/로그 처리이며 MORAI나 ROS2 운영 노드 start/stop/restart를 수행하지 않았다.

## 8. 실제 보행자 회피 시험에 남은 조건

- 실제 동기화된 더 긴 reference/route continuation을 기록해야 한다. 기존 local_path를 바꾸지 않고 /planning/global_path 등을 읽기 전용으로 저장할 수 있으나, 현재 112건에는 없으므로 다른 시점 경로를 섞지 않는다.
- reference가 길어도 실제 점유/road corridor가 관측·검증되었다는 의미는 아니다. 차량 전체 footprint의 앞/옆/뒤 공간과 복귀 구간의 점유 검증이 필요하다.
- 기존 자료의 거리/속도/정지 보행자 분류는 UNKNOWN이다. 실제 보행자 장면, 좌표/시간 정합 및 uncertainty 검증이 필요하다.
- 실제 차량 형상·wheelbase·조향 한계 및 path-start pose 연결, 시간 기반 조향률/동역학 추종을 검증해야 한다. 현재 곡률 한계와 차량 모델은 기존 값 그대로이며 물리 검증을 새로 완료한 것은 아니다.
- C2 진단 곡선의 물리적 적합성과 모서리/가림/다중 장애물에 대한 영향을 별도로 검증해야 한다. 입력 수치 노이즈를 제거했다는 이유로 도로 경계를 승인하지 않는다.
- 현재 기록은 기준 미충족으로 STOP이다. 차선 변경 상태기계의 근거/안전 조건을 우회하거나 APF 힘을 조향으로 직접 연결하지 않는다. 실제 차량 제어는 이번 작업 범위에서 계속 비활성이다.
