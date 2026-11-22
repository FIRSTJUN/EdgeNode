# APF 독립 반발력·우회·복귀 검증 — 2026-11-10

차선 ID/지도 변경 허가/카메라 교정 승인과 APF 수학·경로 기하 평가를 분리했다. 합성 직선·곡선에서 충돌 없는 우회 후 원래 경로로 복귀하는 후보를 확인했다. 기존 K-City 112건 재생은 여전히 전부 거부됐으며 실제 정지 보행자 장면 단계 D는 미완료다.

모든 결과는 SHADOW_ONLY, approved=false, actuation_enabled=false다. 독립 실험의 geometry_feasible은 관측/도로/운행 승인과 별개다. 기존 차선 변경 상태기계의 조건은 변경하거나 우회하지 않았고 기존 LocalPath/Pure Pursuit/PID/운영 YOLO·LiDAR·차선 노드는 수정하지 않았다. MORAI/운영 노드를 재시작하거나 제어에 연결하지 않았다.

## 1. 기존 APF와 반발력 계산식

apf_shadow.py는 차량 위치에서 Fx,Fy를 적분해 다음 위치로 이동하는 일반적인 2D APF가 아니다. 기준 경로 q(s)에 대해 후보 p(s,a)=q(s)+n(s)b(s)a를 구성하고, 하나의 횡이동 진폭 a를 APF 비용으로 최적화한다. 따라서 차량 위치의 힘이 0이어도 경로 앞쪽 샘플이 장애물 영향 범위에 들어가면 회피 후보가 생긴다.

단위는 potential gradient units이며 Newton이나 조향 명령이 아니다. 장애물 i의 관측 중심 o_i, 최소 반경 .35m, uncertainty u_i에 대해 기존 팽창 반경 R_i=max(.35,r_i)+u_i+.8m이다. 아래는 코드와 같은 clipped potential이다.

```
rho_i = ||p-o_i|| - R_i
d_i   = max(rho_i, 0.15m)
z_i   = max(1/d_i - 1/5m, 0)
U_rep = sum_i 25*z_i^2
F_i   = 50*z_i/d_i^2 * (p-o_i)/||p-o_i||  if rho_i>0.15m and d_i<5m
        0                                otherwise
U(a)  = 0.12*a^2 + mean_s(U_rep(p(s,a)))
dU/da = 0.24*a - mean_s(sum_i(F_i) dot n(s) * b(s))
```

진폭 gradient는 [-10,10]으로 제한하고 step=.15 및 backtracking, 최대 60회, 변화<1e-4 수렴 조건을 사용한다. 기존 support는 장애물 station 전후 최대 15m, quintic smoothstep u^3(10-15u+6u^2)의 상승/하강 곱이다. 기존 seed는 .7/1.7m, 진폭은 .25–2m다. 이전 방향 후보 비용이 새 최솟값의 1.15배+.02 이내이면 기존 방향을 유지하는 hysteresis도 재사용했다.

공용 repulsive_field를 추출해 최적화와 진단이 같은 계산식을 사용하게 했다. 음의 수치 미분과 벡터 계산이 일치하고 장애물 반대 방향임을 테스트했다. 기존 generate 호출의 검색값과 검사 기준은 유지했다. 수정 전 원본 소스를 보존해 합성 10건+기록 112건 총 122건을 비교했으며 후보 점 최대 차이 0m, 선택 방향·거부 사유 모두 동일했다.

## 2. 반발력 방향·거리 검증

반발력 단독 테스트는 차량 중심/평가점 (0,0), yaw=0, 반경 .35m, uncertainty=.1m, R=1.25m를 사용했다. 궤적 시험의 장애물은 30m 앞이므로 아래의 단독 힘 질의 거리와 구분한다. 근접 힘 질의를 했다는 사실은 그 위치에서 차량이 안전하게 움직일 수 있다는 뜻이 아니다.

| 상황 | 장애물 (x,y)m | 중심 거리 m | Fx | Fy | 크기 | 횡방향 |
|---|---|---:|---:|---:|---:|---|
| 없음 | 없음 | — | 0 | 0 | 0 | 없음 |
| 정면 | (3,0) | 3.000 | -6.06414 | 0 | 6.06414 | 대칭/미정 |
| 좌측 | (3,1.5) | 3.354 | -2.78053 | -1.39027 | 3.10873 | 우측 |
| 우측 | (3,-1.5) | 3.354 | -2.78053 | +1.39027 | 3.10873 | 좌측 |
| 매우 가까움 | (1,0) | 1.000 | 0 | 0 | 0 | 평탄 구간/겹침 |
| 범위 밖 | (10,0) | 10.000 | 0 | 0 | 0 | 없음 |

기존 potential의 실제 힘 작용 범위는 경계로부터 .15<rho<5m, 이 사례의 중심 거리로는 1.40<r<6.25m다. 장애물 반경/uncertainty에 따라 범위가 달라진다.

| 중심 거리 m | 기존 반발력 크기(임의 potential 단위) |
|---:|---:|
| 1.00 / 1.40 | 0 / 0 |
| 1.41 | 약 11816.41 |
| 1.50 | 3040.00 |
| 2.00 | 100.74074 |
| 3.00 | 6.06414 |
| 4.00 | 1.08189 |
| 5.00 | .23704 |
| 6.00 | .02333 |
| 6.25 이상 | 0 |

활성 구간에서는 멀어질수록 감소한다. 하지만 전체 거리에서 단조 감소하는 물리적 힘은 아니다. d=.15 하한 때문에 안쪽 potential이 평탄해져 기울기=0이 되는 근접/겹침 문제가 있다. 경계에는 기울기 불연속도 있다. 이는 기존 코드의 정확한 수학적 기울기이지만 좋은 근접 회피 모델이라는 뜻은 아니다. coincident point도 0벡터로 기록하고 FLOOR_PLATEAU_OR_OVERLAP으로 표시한다. 힘 0을 안전의 증거로 쓰지 않는다. 아주 가까운 경로는 시작/복귀 구간 부족 및 충돌 검사로 거부한다.

정면에서는 Fx만 음수이고 Fy=0이라 힘 벡터 하나로 좌우를 정할 수 없다. 후보 비용 tie의 결정적 순서와 기존 hysteresis를 사용했다. y=[0,.001,-.001,.005,-.005,0,.01,-.01,0]m 지터 9회에서 진단 프로필은 좌측을 계속 유지했다. 이는 도로상 좌측 변경 허가가 아니라 대칭 수학 실험의 방향 기억이다.

원본은 map XY 미터이며 기록의 local_path/odom frame=map, 장애물은 observed_map_xy_m다. 그래프는 ego yaw를 적용해 x 전방/y 좌측으로 표시한다. sensor raw 좌표를 map 좌표로 가정하지 않았다. 실제 기록 좌표 정확도는 UNKNOWN이다.

## 3. 독립 탐색 프로필과 안전 기준

기존 호출 generate는 그대로 기준선이다. 새 generate_diagnostic은 독립 평가 도구에서만 호출한다. 기존 상태기계와 TrialPolicy는 여전히 generate를 호출한다.

| 항목 | 기존 기준선 | 독립 footprint_search |
|---|---|---|
| 최대 횡이동 탐색 | 2m | 4m |
| support 반길이 | 15m | 20m |
| seed | .7,1.7m | .7,1.7,2.9,3.7m |
| potential 반경 | R | R+1.4m(차량 반폭 proxy) |
| attraction/gain/reach/step/반복 | .12 / 50 / 5 / .15 / 60 | 동일 |
| 최종 장애물 팽창/차량 모델 | R, half length 2.9m / half width 1.4m | 동일 |
| 곡률 한계 | tan(.7*.610865)/2.84 = .1604669/m | 동일 |
| 곡률 jump 한계 | .04/m | 동일 |
| 충돌 판정 | footprint clearance<=0 거부 | 동일 |

탐색 구역 확장은 도로 공간 허가가 아니다. 최종 충돌·곡률 기준을 완화하지 않았다. 비용에 추가한 1.4m는 횡폭을 고려하는 proxy이며 전체 회전 직사각형 potential은 아니다. 최종 검사는 기존 full rectangle과 팽창 장애물의 최소 이격으로 수행한다. 겹침 평탄 구간 자체는 진단에서도 남고, 넓어진 potential 안에서 seed가 갇힐 수 있어 다중 seed가 필요하다. 이 진단을 그대로 실차 경로 생성기로 채택하지 않았다.

기존 원래 local_path는 복사/조회만 하고 수정하지 않는다. 후보 좌우·선택·복귀 구간을 따로 보존한다. 누락된 도로 corridor를 항상 true인 가짜 허가로 대체하지 않는다. road_approval=UNKNOWN, approved=false가 유지된다.

## 4. 단계 A — 합성 직선

기준 경로 (0,0)→(60,0), 정지 장애물 station=30m. safety clearance는 차량의 보수적 외곽과 .35+uncertainty+.8로 팽창한 장애물 사이의 값이다.

| 장애물 | 기준선 선택/최소 이격 | 진단 선택/최소 이격 | 진단 최대 곡률 |
|---|---|---|---:|
| 정면 (30,0) | 좌우 모두 거부, -.650m | 좌측, +1.303m | .05499/m |
| 좌측 (30,.9) | 우측, +.152m | 우측, +1.407m | .04446/m |
| 우측 (30,-.9) | 좌측, +.152m | 좌측, +1.407m | .04446/m |

정면 진단 진폭은 좌/우 약 ±3.953m이며 둘 다 기하 검사 통과했다. 선택된 왼쪽은 tie 기억 결과다. 원래 경로에서 .01m 이상 벗어나기 시작하는 station은 11.4m, 원래 경로로 .01m 이내 복귀하는 station은 48.6m다. 연속 b(s)의 support는 10–50m다.

장애물 없음과 영향 범위 밖(y=10m)은 원래 경로 기하만 반환했고 빈 공간 운행을 승인하지 않았다. 너무 가까운 장애물 x=1m와 경로 끝 x=59m는 INSUFFICIENT_APPROACH_OR_RETURN으로 거부했다. 진폭을 키워 억지로 통과시키지 않았다.

## 5. 단계 B — 합성 곡선과 복귀 연속성

곡률 반경 150m, 길이 60m, 입력 간격 .1m인 곡선에 station=30m의 정면/좌우 .9m 장애물을 배치했다. 실제 map 폴리라인의 corner와 APF 효과를 구분하기 위해 합성 입력을 촘촘히 구성했다.

| 장애물 | 기준선 | 진단 선택 / 이격 | 진단 곡률 |
|---|---|---|---:|
| 정면 | 좌우 충돌 거부 | 우측 / 1.298m | .05896/m |
| 좌측 | 우측 이격 .151m | 우측 / 1.404m | .04935/m |
| 우측 | 좌측 이격 .152m | 좌측 / 1.409m | .05133/m |

직선·곡선의 정면/좌/우 총 6가지 우회 케이스 중 기준선은 4개, 진단은 6개에서 기하 후보를 선택했다. 별도의 no-obstacle/outside/too-close/short-return 케이스를 성공률에 섞지 않았다. 이 합성 개수는 실제 도로 성공률이나 차선 인식 정확도가 아니다.

선택된 진단 6개 모두 끝점 위치 오차=0, 끝점 heading 오차=0, 원래 끝점 curvature와의 차=0, returned_to_reference=true였다. 최대 curvature jump는 약 .00275/m로 .04/m 이내였다. 복귀 구간에서 safety clearance는 양수였고 후미가 장애물을 지난 뒤 .01m 이상 재접근하는 감소는 관측되지 않았다.

b(s)는 단일 장애물에서 C2 smoothstep이므로 기준 경로가 C2이면 위치·접선·곡률의 연속 연결을 갖는다. 이론적 C2와 .1m 간격 수치 검사 결과를 구분한다. 복수 bump의 max 결합이나 꺾인 입력 reference에서는 C2가 보장되지 않는다. continuous collision proof=false이며 시간 기반 차량 동역학 추종을 검증한 것이 아니다.

## 6. 단계 C — K-City 저장 기록 재현 및 이전 실패 원인

원본: local_data/pedestrian_validation/scene_evaluation/live_gated/events.jsonl, SHA256=477938089ffdb25cfdb8ae8019ba2ebb92e7b53ff665ab75c80b57074fe20725. 동일 path/odom/장애물/uncertainty/motion/stamp를 보존해 112건을 계산했다. 합성 정지 label이나 긴 경로를 주입하지 않았다. 실제 측정 정확도와 분류는 UNKNOWN이다. 저장 freshness도 별도 보존하여 이 수학 재생이 현재 유효 센서/도로 승인을 뜻하지 않게 했다.

두 프로필 모두 112건에서 선택된 detour=0. 99건에서 좌우 후보 각 1개(총 198개)를 생성했다.

| 후보 거부 | 기준선(198개) | 진단(198개) |
|---|---:|---:|
| KNOWN_OBSTACLE_COLLISION | 198 | 0 |
| STEERING_LIMIT | 198 | 198 |
| CURVATURE_DISCONTINUITY | 198 | 198 |
| ROAD_AND_PERCEPTION_UNVERIFIED | 198 | 198 |

마지막 항목은 기하 실패와 별개의 승인 부족 표시다. 후보를 넓히면 충돌은 피할 수 있어도 급격한 경로는 허용하지 않았다.

| 값 | 기준선 | 진단 |
|---|---:|---:|
| 후보 최소 이격 중앙값 | -.901m | +.411m |
| 후보 최악 이격 | -1.381m | +.196m |
| 최대 곡률의 후보별 중앙값 | .490/m | 1.405/m |
| 최대 곡률 jump의 중앙값 | .546/m | 2.066/m |

분리한 실패 원인:

1. 정면 기준선 진폭 상한 2m는 합성 조건의 최소 측면 필요량 1.4+1.25=2.65m에도 못 미친다. 이는 충돌 기준을 낮출 문제가 아니라 탐색 범위·비용 모델의 한계다.
2. 원래 비용은 중심점과 장애물의 거리지만 최종 검사는 full footprint여서 중심점만 멀어진 후보도 충돌할 수 있다.
3. 저장 경로는 길이 20m이고 장애물 뒤 복귀 여유가 6.549–6.614m(중앙값 6.577m)뿐이다. 큰 횡이동을 이 짧은 구간에서 되돌리면 곡률이 커진다.
4. 기존 선형 보간/차분 검사로 계산된 원래 reference 자체의 최대 곡률은 .17777/m로 제한 .16047/m보다 높았다. 이것은 실제 도로 곡률의 참값이 아니라 기록 polyline과 수치 검사상의 값이다. Frenet normal을 이 polyline에서 구해 큰 offset을 더하면 vertex 주변의 급변이 증폭된다.
5. 바닥 .15m의 flat potential과 다중 local minima도 있다. 위험 영역 안에서 raw force가 0이 되는 것은 직접 힘 제어에 부적합하다.

실제 첫 후보 기록에서 ego와 장애물 거리는 약 13.43m라 ego 지점 Fx/Fy=0이었다(영향 범위 밖). 하지만 앞쪽 경로 샘플의 potential은 활성화되어 후보가 생성됐다. 따라서 ego 힘 0을 APF 미작동으로 해석하지 않는다.

원래 path를 바꾸거나 곡률 검사를 느슨하게 만들어 이 기록을 통과시키지 않았다. 단계 C는 재생/원인 분석을 완료했지만 안전한 회피·복귀 후보 확보에는 실패했다.

## 7. 단계 D — 현재 K-City 센서 관측

독립 observer와 기존 YOLO·LiDAR fusion 소스를 /shadow/apf_independent/*로 격리해 15초 실행했다. Lane ID/지도 허가/차선 변경 상태기계를 실행하거나 해당 안전 조건을 수정하지 않았다.

- 관측 평가 74회, YOLO 카메라 수신 450개·추론 완료 54회.
- 카메라–LiDAR paired cloud 54개.
- 보행자 boxes 최대 0개, track 있는 평가 0회, 검증된 stationary track 0개.
- input_status=UNKNOWN 74회, actuation_enabled=true 0회.
- first_camera.jpg에서도 평가 가능한 정지 보행자 장면이 확보되지 않았다.

따라서 실제 정지 보행자 우회·복귀 단계 D는 **미완료**다. 현재 센서 연결을 확인했다는 사실을 실제 장애물 회피 성공으로 보고하지 않는다. 빈 detection/track을 도로의 검증된 free-space로 취급하지 않는다. MORAI에 보행자를 임의 생성/이동하거나 운영 노드를 재시작하지 않았다.

## 8. 시각화·수정 파일·테스트

산출물 루트 local_data/apf_independent/:

- evaluation_final/A_straight.{png,svg}: 직선 좌우/선택/복귀/footprint/반발 방향.
- evaluation_final/B_curve.{png,svg}: 같은 항목의 곡선 실험.
- evaluation_final/C_recorded.{png,svg}: 실제 저장 좌표의 거부 후보.
- evaluation_final/force_distance.{png,svg}: 거리별 힘과 평탄 구간.
- synthetic.jsonl, recorded.jsonl, forces.json, symmetric_jitter.json, candidates.csv, forces.csv, summary.json, baseline_equivalence.json은 evaluation_final 아래 있다.
- live_01/{frames.jsonl,summary.json,first_camera.jpg}: 실제 현재 센서 관측.
- apf_before.py: 수정 전 기준선. tests.xml: 회귀 기록. protected_hashes/protected_check.json: 보호 소스 대조.

그래프는 gray=기존 경로, orange/blue=좌우 후보, green=선택 기하 후보, magenta=복귀, red=장애물/팽창 안전반경이다. 보라색 힘 화살표는 방향을 보기 위해 정규화했고 크기는 별도 distance 그래프/CSV로 표시한다. 도로 폭이나 차선 허용 영역을 그려 넣지 않았다.

수정 파일:

- edgenode_perception/apf_shadow.py: shared repulsive_field/footprint_clearances 추출, 기본 generate 보존, 독립 generate_diagnostic 추가.
- edgenode_perception/apf_diagnostics.py: 힘/차량 이격/곡률/연속성/복귀 감사.
- test/test_apf_independent.py: 신규 수치 미분·대칭·거리·평탄 구간·같은 안전 기준·복귀·불변·UNKNOWN 테스트.
- tools/perception/evaluate_apf_independent.py, plot_apf_independent.py, check_apf_independent.py.
- 이 보고서.

테스트 **150 passed**(신규 13개 및 기존 APF·상태기계·차선·person fusion/postprocess·LiDAR 회귀). 수정 전/후 기준선 122건의 경로 좌표 최대 차이=0, 선택/거부 모두 동일. 보호 대상 148개 파일 hash 변경=0. 승인 상태기계·Pure Pursuit/PID·YOLO/LiDAR/차선 운영 코드 변경 없음. 기존 호출자는 진단 프로필로 전환되지 않았다.

재현(컨테이너, 새 output 디렉터리 필요):

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:/workspace/ros2_ws/src/edgenode_planning:$PYTHONPATH
/usr/bin/python3 /workspace/tools/perception/evaluate_apf_independent.py --output /workspace/local_data/apf_independent/new_eval --events /workspace/local_data/pedestrian_validation/scene_evaluation/live_gated/events.jsonl --baseline /workspace/local_data/apf_independent/apf_before.py
/usr/bin/python3 /workspace/tools/perception/plot_apf_independent.py --evaluation /workspace/local_data/apf_independent/new_eval
```

실제 센서 관측 도구는 /opt/rf-inference/bin/python으로 check_apf_independent.py --duration 15 --output <새 경로>를 사용한다. 임시 생성한 source/observer만 시작·종료하고 기존 운영 노드에 명령을 보내지 않는다. observer는 정지·속도·경로 명령을 발행하지 않고 status JSON만 발행한다.

## 9. 실제 MORAI 저속 회피 시험 전에 필요한 조건

- 실제 정지 보행자 장면을 확보하고 YOLO/LiDAR association, 차량/장애물 frame·time sync, 거리·uncertainty·정지 분류의 검증 근거를 갖춰야 한다. 현재 단계 D는 미완료다.
- 보수적 2.9/1.4m 차량 모델, 2.84m wheelbase 및 조향 한계가 대상 차량에 맞는지 확인해야 한다.
- 원래 경로를 덮어쓰지 않으면서도 필요한 접근·복귀 구간을 제공하는 충분히 긴 읽기 전용 reference가 있어야 한다. 이번 20m 기록의 6.58m 복귀 구간으로 큰 회피를 강제하지 않는다.
- polyline/normal의 수치적 곡률 급변을 구분하고, 후보의 위치/접선/곡률 연속성과 조향률·차량 동역학 추종을 추가 검증해야 한다. 단순 reference smoothing으로 원래 경로를 바꿨다고 숨기지 않는다.
- 근접 flat potential, seed 민감도·local minima, 다중 장애물, 가림/소실, 움직이는 장애물, 좁은 공간/비상 정지에 대한 실패 검증이 필요하다.
- 독립 기하 실험과 별도로 실제 road corridor/점유/복귀 여유·변경 허용을 검증하고 기존 상태기계 안전 조건을 충족해야 한다. 독립 APF의 큰 횡이동이 실제 도로에 들어맞는다고 가정하지 않는다.
- 이번 구현은 명령 발행 경로가 없다. 실제 저속 추종 시험은 별도의 검토된 통합·제어 조건이 필요하며, APF 힘을 조향에 직접 적용하는 방식으로 전환하지 않는다.
