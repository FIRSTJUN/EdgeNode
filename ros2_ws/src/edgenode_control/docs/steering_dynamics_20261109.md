**Control 조향 비교 및 후보 C 적용 — 2026-11-09**

기준은 origin/planning의 74e3ee9537a3938427cf179daec05e197529705b이다. 시작 시 tracked Control diff가 없음을 확인했다. 실제 주행/enable_drive 변경/차량 명령은 실행하지 않았다. 아래 수치는 오프라인 모델의 재현 결과이며 실제 MORAI 개선을 실측한 수치가 아니다.

**기존 흐름과 원인**

1. EgoVehicleStatus 속도 벡터 크기를 m/s로 보고 ×3.6하여 km/h로 사용한다. odometry quaternion에서 yaw를 계산한다.
2. 모든 경로 선분으로 XY 투영하여 최근접 arc를 고르고, arc+lookahead 위치를 XYZ 선분 보간한다. 같은 거리는 먼저 나온 선분을 선택한다. 이전 진행 arc/index 상태는 없다.
3. `Ld=clamp((v_kmh/3.6)*0.45,2.5,10)`이다. 0~20km/h에서2.5m에 고정된다.
4. `forward=cos(yaw)*dx+sin(yaw)*dy`, `left=-sin(yaw)*dx+cos(yaw)*dy`. alpha는 등가적으로 `atan2(left,forward)`이며 기존 코드에 별도 alpha 계산은 없었다.
5. `kappa=2*left/(dx²+dy²)=2*sin(alpha)/distance`. `angle=clamp(atan(2.84*kappa),±0.610865)`; `normalized=clamp(angle/0.610865,±1)`.
6. MORAI `front_steer=clamp(-normalized,±0.70)`이다. 별도 steering PID/gain/속도별 최종 amplitude scaling/filter/rate limit는 없었다.

짧은 저속 lookahead와 필터 부재가 동일 pose/heading 노이즈를 조향 진동으로 전달함을 모델에서 재현했다. 코너 곡률에 따른 preview 변화가 없고 조향이 즉시 전달되어 진입/apex/탈출의 변화량과 jerk가 컸다. 다만 실제 주행 로그를 이 분석에서 수집하지 않았으므로 실차의 모든 원인을 확정하지 않는다.

**후보 정의**

- A: 기존 measured-speed preview × 곡률 factor, 연속적인 curvature/preview 필터만 적용.
- B: A + 실제 dt 기반 slew limit. rate=1.2+(3.0-1.2)/(1+(v/30)²) [normalized/s], max_delta=rate*dt.
- C: A + 같은 polyline의 진행 투영 역행 방지 + 속도/PP곡률에 따른 1차 조향 필터. 최종 선택.

원래 target point interpolation을 유지한다. C의 progress lock은 정확히 같은 polyline에만 사용한다. local path의 시작점이나 형상이 바뀌면 이전 local index/arc를 버린다. 다른 경로의 index를 강제로 유지하지 않는다. 현재 비교에서는 target index jumping 자체가 주된 문제라는 근거가 없었다.

**선택한 C의 수식**

path curvature는 현재 투영점부터 max(8m,2*baseLd) 구간에서2m 간격으로 보간하고, 세 점 외접원 곡률의 최대 절댓값을 사용한다. raw waypoint 간격에 직접 의존하지 않는다.

`a_L=1-exp(-max(dt,0)/0.25)`로 경로 곡률과 lookahead를 각각 연속화한다. `factor=clamp(1.4/(1+4*kappa_path_filtered),0.65,1.4)`. `Ld_requested=clamp(baseLd*factor,2.5,10)`. 최종 Ld는 기존 경계를 다시 적용한다. 두 연속 상태 때문에 코너 탈출 직후 잠시 preview가 더 줄었다가 복귀할 수 있다.

`b=1/(1+(v_kmh/30)²)`, `tau=0.20*(0.25+0.75*(1-b))/(1+8*abs(kappa_PP))`. `a_s=1-exp(-max(dt,0)/tau)`, `steer=previous+a_s*(raw-previous)`. 저속/큰 곡률은 빠르게, 고속/직선은 더 강하게 평활한다.

C에는 hard steering rate limiter가 활성화되지 않는다. B가 cold-start apex 등에서 더 큰 추종 지연을 만들었기 때문이다. C는 DC gain1이며 정상 상태에서 기존 최대 조향에 수렴한다. clamp는 필터 전후 모두 기존±0.70을 적용한다.

**파라미터**

기존 값은 모두 그대로다: wheelbase2.84m, max_wheel_angle0.610865rad, lookahead min2.5/max10/preview0.45, steering_sign-1, command clamp0.70, PID0.14/0.015/0.02, integral limit12, accel0.60/brake0.80.

새 값: steering_dynamics_enabled=true; steering_straight_lookahead_factor=1.4; steering_curvature_lookahead_gain_m=4.0; steering_lookahead_filter_tau_sec=0.25; steering_filter_tau_high_speed_sec=0.20; steering_speed_transition_kmh=30.0.

직선 예:5/20km/h에서2.5→3.5m,50km/h에서6.25→8.75m. 급커브 저속에서는 기존2.5m까지 줄어든다. 조향 최대각이나 최종 gain을 줄이는 방식이 아니다.

**오프라인 비교 조건**

10개 시나리오×각3속도×원본/A/B/C=120회. 긴 직선, 완만한 좌/우회전, R7m 90도 코너, S자, 진입, cold-start apex, 탈출, 불균일 간격,1m lateral offset 진입을 포함한다. 각 후보에 같은 deterministic pose noise를 입력했다.30Hz,2.84m kinematic bicycle,100ms actuator lag,고정 속도 모델이다. tire/slip/차체 기준점/MORAI actuator를 검증한 모델이 아니다.

종점 감속을 모델링하지 않았으므로 마지막10m는 주행 비교에서 제외했다. 종점까지 고정속도로 가는 초기 스트레스 결과는 /tmp/edgenode_steering_endpoint_stress에 별도 보존했다. 실제 stop behavior는 원본/신규 unit test에서 별도로 검증했다. 최초 출력0→command 변화량도 startup_step_abs와 steering_delta_peak_with_startup으로 분리했다.

아래는 각 조건별 지표의 산술 평균이다. delta는 normalized command/frame, jerk는 세 번째 시간 미분 [normalized/s³], RMS는 m이다. 최대 조향은 전체 조건의 최대값이다.

| 후보 | 추종 RMS m | frame delta peak | startup 포함 delta peak | jerk peak | 전체 최대 조향 | 실패 |
|---|---:|---:|---:|---:|---:|---:|
| baseline | 0.04097 | 0.07877 | 0.22675 | 2685.4 | 0.70 | 0 |
| A | 0.05186 | 0.06567 | 0.21404 | 2205.4 | 0.70 | 0 |
| B | 0.05989 | 0.07006 | 0.07006 | 2206.7 | 0.70 | 0 |
| C | 0.04970 | 0.06568 | 0.13477 | 1067.4 | 0.70 | 0 |

C는 jerk/진입/apex/탈출의 균형이 가장 좋았다. 평균 추종 RMS는 원본보다0.00873m 증가했고, 조건별 최대 증가량은0.02757m(cold-start apex5km/h)이다. 모든 측정값이 개선된 것은 아니다. B는 startup delta를 가장 강하게 제한하지만 평균 추종 RMS0.05989m로 지연 비용이 가장 컸다.

| 지표 | 원본 평균 | C 평균 | 변화 |
|---|---:|---:|---:|
| 코너 진입 증가율 | 1.93219 | 1.58145 | -18.2% |
| apex delta | 0.04418 | 0.03384 | -23.4% |
| 탈출 unwind rate | 1.25764 | 0.82634 | -34.3% |
| 곡률 discontinuity | 0.01749 | 0.01502 | -14.1% |
| target index jump | 1.00000 | 1.03333 | +3.3% |

target index jump는 평균1.00→1.03으로 개선되지 않았다. 보간이 이미 존재하고 local index가 경로 갱신에 따라 변하기 때문에 이를 진동 원인으로 단정하거나 index를 고정하지 않았다.

| 직선 속도 | 원본 조향 RMS | C 조향 RMS | 변화 |
|---|---:|---:|---:|
| 5km/h | 0.04376 | 0.01527 | -65.1% |
| 20km/h | 0.04618 | 0.01040 | -77.5% |
| 50km/h | 0.00947 | 0.00151 | -84.0% |

**기존 기능 보존 및 검증**

PID class와 longitudinal if/else, explicit stop 메시지, safe-stop 메시지는 AST 비교로 원본과 동일함을 확인했다(새 steering 상태 reset만 추가). 명시적 정지0.65/steering0과 watchdog 정지0.80/steering0은 smoothing을 우회한다. PP/dynamic_lookahead/steering_command 원본 파일은 변경하지 않았다.

Control package rebuild 성공. 전체 관련 pytest:752 passed,4 skipped,490 subtests passed(기존 Matplotlib warning1개). Planning/localization/perception/bringup/models/compose 해시와 Control 밖 git status가 작업 전과 동일한지 검증했다.

**진단과 실제 저속 시험**

신규 /control/steering_diagnostics에는 actual dt, base/final lookahead, raw/filtered path curvature, target world point/local index/current arc, alpha, PP curvature, raw/final front steer, filter tau, stop override가 담긴다. /control/pure_pursuit_steering은 기존대로 raw PP 출력이며 최종 명령과 혼동하지 않는다.

운영자가 기존 Control 프로세스를 정리하고 새 코드를 로드해야 적용된다. 이 작업은 실행 중 노드 재시작이나 차량 명령을 보내지 않았다. 우선 정지 상태에서 YAML/진단을 확인하고, 감독하의 저속 직선→좌우 코너→S자에서 조향 lag, apex 경로 오차, 탈출 잔여 조향, 최대각 사용을 기록한다. 수동 개입/시뮬레이터 일시정지를 준비하고 고속 확대는 그 기록 확인 후 결정한다.

원본 동작 비교는 정지 상태에서 steering_dynamics_enabled=false로 선택할 수 있다. 이 옵션은 파일을 원격 버전으로 restore하는 것이 아니라 원래 command 경로를 선택한다.

**재현 및 산출물**

`PYTHONPATH=ros2_ws/src/edgenode_control python3 ros2_ws/src/edgenode_control/test/offline/compare_steering.py --output /tmp/steering_comparison` (ROS 사용 없음).

/tmp/edgenode_steering_final/comparison.json: 가정·파라미터·코드 해시·전체120개 결과. metrics.csv: max/mean absolute steering, delta, jerk, alpha/curvature jump, target index/world point jump, 단계별 증가/감소율과 추종 오차. 각 trace CSV와 steering_comparison.png 포함. 작업 전 원본은 /tmp/edgenode_steering_* 백업 경로에 보존했다.
