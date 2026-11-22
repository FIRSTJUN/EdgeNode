# 조향 진동과 저속 현상: 확인된 근거와 다음 기록

후속 실제 주행 기록 분석은 [steering_review_20261108.md](steering_review_20261108.md)를 참고한다.
아래 저속 분석은 해당 추가 기록 이전의 결과다.

이번 변경은 조향/속도 튜닝이 아니라 원인 분리용 계측이다. 사용자가 요청한
현재 진동과 동일한 조건의 로그가 없으므로 조향 안정화 효과를 주장하지 않는다.
steering_sign=-1, Pure Pursuit, Lookahead, PID, 가속·제동 상한, 2m 경로 이탈 제한,
Watchdog 및 코너 감속 계산을 변경하지 않았다. 운영 노드를 재시작하거나 주행을 활성화하지 않았다.

## 현재 코드 분석

Lookahead = clamp(GPS km/h / 3.6 * 0.45, 2.5, 10) m.

| 속도 km/h | Lookahead m |
|---:|---:|
| 1 | 2.5 |
| 10 | 2.5 |
| 20 | 2.5 |
| 30 | 3.75 |
| 50 | 6.25 |

20km/h까지 2.5m에 머물며, 작은 목표점 횡방향 변화에도 민감할 가능성이 있다.
Pure Pursuit는 최근접 segment에 투영하고 arc+lookahead 위치를 선형 보간한다.
최근접 vertex를 그대로 목표점으로 고르는 구조는 아니다. 고정 경로에서 보간은
연속적이지만, 업데이트된 local path/pose/yaw가 흔들리면 계산 목표점도 바뀔 수 있다.
현재 Control은 조향 변화율 제한이나 목표점 상태 필터 없이 raw 계산값을 부호 변환·포화한다.
변화율 제한을 추가하면 초기 코너 응답도 지연하므로 실제 진동 증거 없이 적용하지 않았다.

기존 코드의 조향 모델은 LEFT-positive Pure Pursuit 값에 -1을 곱해 RIGHT-positive
MORAI 명령으로 변환하고 ±0.70으로 제한한다. 순수 계산은 wheelbase 2.84m,
최대 휠 각 0.610865rad를 사용한다. 이 정규화 모델에서 명령 포화가 제한하는
최소 곡률 반경은 약 6.2m다. 감속으로 조향 기하학 한계를 해결할 수는 없다.

가속·제동은 목표 속도와 선택된 GPS 속도의 PID 오차로 결정한다. 조향 절대값이나
부호 전환 횟수 때문에 직접 가속을 낮추는 분기는 없다. 경로/방향 오류, 센서 만료,
입력 부족 등의 안전 조건은 기존대로 정지시킨다. 타이어 저항이나 MORAI 동역학에
의한 간접 감속은 명령/휠 각/실제 속도 기록으로 별도 확인해야 한다.

## 기존 MORAI 기록의 결과

모든 저장 세션을 확인했지만 현재 고속 진동을 담은 기록은 없다. 주행한 두 세션은
전방 감속 기능 구현 전의 저속 기록이므로 현재 코너 감속의 오작동 증거로 사용할 수 없다.
아래 속도·오차는 ACTIVE 행 기준이며, 방향 전환은 원본 약 30Hz /ctrl_cmd로 계산했다.

| 세션 | 목표 km/h | GPS 최고 km/h | 조향 변화폭 normalized | 방향 전환 | 최대 경로 오차 m |
|---|---:|---:|---:|---:|---:|
| 20261107T205702_973905Z | 1.0 | 0.933 | 0.0575 | 0 | 0.198 |
| 20261107T212311_641776Z | 0.8 | 0.932 | 0.1537 | 0 | 0.334 |

두 세션 모두 Lookahead=2.5m이며, 명령과 휠 각의 관찰 비율은 약 35deg/normalized다.
신선한 샘플에서 양의 MORAI 명령과 음의 IMU yaw rate(우회전)가 일치했다.
이는 기존 -1 부호를 유지할 근거이며 정확한 응답 지연 측정은 아니다.
기록된 낮은 속도는 낮은 Planning 목표 속도와 일치한다. 이 결과를 현재의 가속
부진 원인으로 일반화할 수 없으며, 두 세션은 수정 전후 동일 조건 시험도 아니다.

## 계측 추가 전후 오프라인 비교

정적 경로의 동일 입력으로 구버전/계측 추가 버전 속도 결과를 직접 비교했다.

| 합성 경로 | 전 km/h | 후 km/h |
|---|---:|---:|
| 직선 | 50.000 | 50.000 |
| 완만한 R=100m 코너 | 44.091 | 44.091 |
| 급한 R=10m 코너 | 13.942 | 13.942 |
| 직선 + 1cm 사인 요동(1m 점 간격, 4m 주기) | 31.178 | 31.178 |

마지막 행은 현재 곡률 추정이 미세 경로 요동에도 민감할 수 있다는 합성 재현이다.
실제 MGeo/local path에 그 요동이 존재한다는 의미는 아니다. 진짜 곡선과 경로 잡음을
구분할 근거 없이 곡률을 지우거나 속도 제한을 완화하지 않았다. 이 비교는 차량
동역학 시뮬레이션이나 실제 속도·경로 오차의 개선 검증이 아니다.

## 추가한 계측

Planning이 /planning/corner_speed_profile (std_msgs/String JSON)을 발행한다.
글로벌/로컬 각각의 속도 제한, 최대 곡률, 실제 제한을 만든 source와 거리/코너 속도,
진행 arc, 상한, 추천 속도, 최종 목표 속도, drive gate와 slew override를 포함한다.
INVALID일 때도 상태를 발행하며 비유한 수는 null로 기록한다. 이 발행은 제어 판단 후
수행하며 목표 속도나 FSM 결정을 바꾸지 않는다.

진단 기록기에 이 토픽과 recommended_speed, speed_curvature, speed_max_curvature를
추가했다. 기존 raw 메시지의 30Hz 명령·휠 각·GPS·IMU·body-frame 목표점·local/global
경로도 함께 기록한다. 10Hz aligned.csv만으로 빠른 조향 진동을 판단하지 않는다.
새 오프라인 analyze_steering.py는 방향 전환(0.01 deadband), 변화율, 변화폭,
속도·오차·휠 각·yaw 방향과 첫 관찰 감속 위치를 JSON/보고서/그래프로 저장한다.

## 다음 시험의 최소 절차

Planning 새 계측 적용은 사용자가 승인한 정지 작업 시간의 기존 소유 process 재시작이
필요하다. 이번 작업에서 재시작하지 않았다. Control 알고리즘/파라미터 변경은 없다.
추후 적용 시 단일 Planning/Control, enable_drive=false, 신선한 센서와 경로를 확인한다.

기존 autonomous 컨테이너에서 사용자가 아래 읽기 전용 기록을 시작한다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
python3 -B /workspace/tools/control/drive_diagnostics.py record --duration 120
```

이 명령은 파라미터/제어 명령을 발행하지 않는다. 주행과 비상정지는 사용자가 별도
관리한다. 이번 작업에서는 이 명령도 실행하지 않았다. 기존 recorder가 있으면
중복 실행하지 않는다. 먼저 낮은 속도에서 동일 경로의 직선·완만한 곡선·급커브를
구분해 기록하고, 일시정지가 가능한 상태에서만 사용자가 속도를 단계적으로 조정한다.

기록 종료 후:

```bash
python3 -B /workspace/tools/control/analyze_steering.py \
  /workspace/local_data/drive_diagnostics/SESSION \
  --output /workspace/local_data/drive_diagnostics/NEW_ANALYSIS
# 동일 조건 수정 전/후 세션이 생긴 경우에만 --compare BEFORE_SESSION 추가
```

현재 경로상 실제 코너가 가까우면 직선에서 감속하는 것이 정상이다. 프로파일의
limiting distance/curvature/source와 원본 경로를 함께 확인한다. 목표가 낮으면
Planning 속도 상한/곡률/감속/게이트를, 목표는 높고 accel이 낮거나 brake가 나오면
Control PID/입력/안전정지를, accel이 충분한데 실제 속도가 낮으면 MORAI 응답을
추적한다. 이 분류만으로 근본 원인을 자동 확정하지 않는다.

모든 대용량 결과는 Git 제외된 local_data/drive_diagnostics 아래에만 저장한다.
