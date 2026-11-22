**코너 접근 추가 튜닝 — 2026-11-09**

기준 A는 이번 작업 직전의 후보 C이다. frozen reference_steering_c.py가 작업 전 helper와 byte hash가 같은지 확인했다. 이전 원본/A/B/C 비교의 문자와 이번 비교의 문자를 혼동하지 않는다. 실제 MORAI 주행/enable_drive 변경/차량 명령은 실행하지 않았다.

**지연 원인과 거리 측정**

기존 C는 현재 곡률만 보는 구조가 아니었다. 이미 max(8m,2*baseLd) 앞의 최대 곡률을 사용했다. 50km/h에서는12.5m이다. 이 최대 곡률로 급커브 apex용2.5m preview를 접근 중에 너무 일찍 선택했다. PP는 arc+Ld 목표점을 쓰므로 이 조기 축소는 raw steering 시작을 늦출 수 있다. 단순히20m max preview만 늘린 초기 후보는 이를 해결하지 못했다.

새 방식은 먼 preview를 준비 정보로 사용하고, 실제 Ld 축소는 첫 코너까지의 거리로 가중한다. 접근에서는 더 긴 목표점으로 먼저 회전을 시작하고, apex에서는 기존 최소2.5m까지 확보한다. 기존 curvature/lookahead tau0.25s와 steering high-speed tau0.20s는 유지한다.

기존 raw→final 명령 시작 거리의 차이는 평균0.336m였다. 최종 raw2.682m 전/final2.385m 전으로 차이0.297m이며, 시작 선행량의 대부분은 raw 목표점 시점 개선에서 왔다. 실제 MORAI telemetry로 모든 원인을 확정한 수치는 아니다.

**최종 선택: 이번 비교 C**

- 첫 코너20m preview. 2m 간격 signed curvature를 사용하고 첫 방향의6m cluster를 평가하여 먼 반대 S-bend를 첫 코너로 고르지 않는다. 실제 입력 끝을 넘어 경로를 만들지 않는다.
- Ld용 곡률은 첫 코너까지의 proximity²로 가중한다. transition=max(6m,2*baseLd). 실제 직선 출구는 연속2개 near-zero curvature support로 확인하고 점진적으로 Ld를 복귀시킨다. 방향만 반전되는 S자는 직선 출구로 해석하지 않는다.
- Planning은 투영점부터20m forward local path를 준다. 뒤쪽 점이 없으면0~4m의 가장 가까운 triplet을 near curvature로 쓴다. 그 값이 앞 코너의80% 이상이면 이미 코너 안으로 인식하여 첫 triplet 중심2m를 새 코너까지의 거리로 오인하지 않는다.
- 접근 중에는 preview curvature로 응답을 조금 빠르게 한다. apex에서는 추가 응답 gain을 fade-out한다. 큰 noisy PP correction 자체가 필터를 불필요하게 약화시키지 않도록 geometry curvature로 response curvature를 제한한다.
- 최종 조향은 여전히 PP 출력에 대한1차 필터이며 DC gain1이다. hard rate limiter는 비활성, 기존±0.70 clamp/최대 회전성 유지.
- D의 작은 feed-forward(8%,최대0.04)는 실험 전용 class에만 남겼다. 추종/jerk 비용과 PP feedback 상쇄 때문에 채택하지 않았다. runtime helper/node에는 feed-forward가 없다.

**파라미터 변경**

새 값 두 개만 추가했다: steering_corner_preview_distance_m:20.0, steering_corner_response_gain_m:4.0. 기존 직선factor1.4, curvature gain4.0m, curvature/Ld tau0.25s, high-speed steering tau0.20s, transition30km/h, minLd2.5/max10/preview0.45 및 wheelbase/steering sign/clamp는 전부 유지했다.

정지 상태에서 steering_corner_preview_distance_m=0으로 이전 C 수식을 비교할 수 있다. 두 방식은 reset 이후 동일한 입력에서 동일 결과임을 unit test했다. steering_dynamics_enabled=false는 그보다 이전 Git 원본 command 경로다.

**비교 조건**

9시나리오×3속도=27조건, 각A/B/C/D. timing은 무노이즈 입력으로, jerk/오차는 동일 deterministic pose noise로 각각 재생하여216 rollouts를 수행했다. 실제 Planning과 같은 projection-first20m local path, 원래 vertex 유지/최대2m 분할,30Hz,100ms actuator lag,고정 속도 kinematic bicycle이다. tire/slip/실제 actuator/차체 기준점은 검증하지 않았다. 마지막10m는 고정속도 종점 문제를 제외했다.

시나리오는 직선, 완만한 좌/우,90도R7m, S자, 진입R12m,탈출R10m,불균일 간격,1m lateral offset이다. 일부 고정속도 stress는 실제 Planning의 코너 속도 제한보다 높으며 실제 주행 권고가 아니다.

시작은 올바른 방향의 normalized 명령>=0.025가4frame 연속인 첫 위치다. 양수 거리는 코너 진입 전이며 값이 클수록 먼저 시작했다. 아래는 조건별 지표의 평균이다. delta [normalized/frame], jerk [normalized/s³], 거리/오차 [m].

| 후보 | final 시작 거리 | frame delta peak | jerk peak | apex RMS | exit residual | path RMS |
|---|---:|---:|---:|---:|---:|---:|
| A | 2.0392 | 0.05587 | 1031.6 | 0.01311 | 0.02286 | 0.03766 |
| B | 2.3247 | 0.05096 | 985.6 | 0.01433 | 0.02270 | 0.03885 |
| C | 2.3847 | 0.05121 | 895.2 | 0.01491 | 0.02241 | 0.03922 |
| D | 2.2323 | 0.05158 | 956.3 | 0.01660 | 0.02236 | 0.04127 |

A=기존 C, B=거리 가중 preview, C=B+geometry/접근별 smoothing, D=C+실험 feed-forward. 모두 실패0, 최대 조향0.70이다.

최종 C는 평균 시작0.345m 선행, delta8.3% 감소, jerk13.2% 감소, 탈출 residual2.0% 감소이다. 직선 RMS는 기존보다 나빠지지 않았다.

모든 지표가 개선된 것은 아니다. apex lateral RMS는13.11→14.91mm(+1.80mm), 전체 path RMS는37.66→39.22mm(+1.56mm)다. 이상적 map curvature 대비 apex correction RMS도0.02267→0.02415로 증가했다. 일부 apex frame delta는 줄었지만 apex 보정량 전체가 감소했다고 주장하지 않는다. 평균 RMS만 최적화하지 않고 timing/연속성과 함께 선택했다.

**대표 시작 거리**

| 조건 | 기존 raw | 개선 raw | 기존 final | 개선 final |
|---|---:|---:|---:|---:|
| gentle_left 30km/h | 2.500 | 2.778 | 1.944 | 1.944 |
| corner_90 10km/h | 1.944 | 2.407 | 1.852 | 2.315 |
| s_bend 20km/h | 2.037 | 2.222 | 1.667 | 1.852 |
| entry 20km/h | 2.037 | 2.407 | 1.667 | 2.222 |
| exit 20km/h | 2.037 | 2.407 | 1.667 | 2.222 |

완만한30km/h 코너처럼 final 시점이 동일한 사례도 있다. 90도10km/h는1.852→2.315m 전으로 약0.46m 선행한다.

**90도10km/h lookahead**

| 코너 진입까지 거리 | 기존 | 개선 |
|---|---:|---:|
| 10m | 3.500m | 3.500m |
| 6m | 3.238m | 3.500m |
| 4m | 2.575m | 3.345m |
| 2m | 2.505m | 2.933m |
| 0m | 2.500m | 2.567m |
| -5.5m | 2.500m | 2.500m |
| -11m | 3.089m | 3.136m |
| -15m | 3.495m | 3.496m |

진입 전4m에서2.575→3.345m로 **더 길게** 유지하여 조향을 미리 시작하고, apex에서는 두 방식 모두2.5m이다. 무조건 더 빨리 짧게 만드는 방법은 채택하지 않았다.

**검증·운영 확인**

Control rebuild 성공. 관련 전체 pytest:781 passed,4 skipped,490 subtests passed,기존 Matplotlib warning1개. 원본 C 복귀, 먼 코너에서도 raw0→final0, forward-only apex 인식, S자/진짜 직선출구 구분, maximum steering, stop/PID/clamp,9개 scenario 회귀를 검증했다.

Planning/localization/perception/traffic-light/crosswalk/bringup/models/compose는 작업 전 해시와 동일하며 Control 밖 git status도 동일하다. PID와 longitudinal/stop 메시지 분기는 유지했다.

/control/steering_diagnostics의 corner_preview_horizon_m,weighted_curvature,lead_curvature,bend_distance_m,current_curvature,bend_exit_distance_m,lookahead_m,target_point,curvature,raw_front_steer,final_front_steer,filter_tau_sec를 함께 기록한다. raw/final 조향 시작 위치와 apex/출구 잔여량을 실제 저속 시험에서 확인한다.

현재 실행 중인 노드는 재시작하지 않았다. 사용자가 기존 중복 Control을 정리하고 한 세트만 새 코드로 로드해야 반영된다. 우선 정지 상태에서 설정/진단을 확인하고, 감독하의 저속 좌/우/90도/S자에서 진입 선행량이 과하지 않은지, apex 횡오차·포화·탈출 counter-steer·정지 override를 확인한다. actual MORAI 성능 보장이 아니다.

**산출물과 재현**

`PYTHONPATH=ros2_ws/src/edgenode_control python3 ros2_ws/src/edgenode_control/test/offline/compare_corner_approach.py --output /tmp/corner_approach`

/tmp/edgenode_corner_approach_final에 comparison.json(가정·reference/runtime/experiment 해시·전체108개 paired 결과),metrics.csv,clean/noisy distance trace CSV,corner_approach.png를 저장했다. 변경 전 파일은 /tmp/edgenode_corner_approach_* backup에 보존했다. 초기 비거리 가중 preview/약한 필터 결과도 /tmp에 별도 보존했다.
