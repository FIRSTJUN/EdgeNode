# 직선 Lookahead 실제 적용 여부 조사 — 2026-11-08

## 결론과 적용 범위

실제 반복 조향의 원인은 아직 확정하지 못했다. 운영 노드·파라미터를 변경하거나
재시작하지 않았다. 새 주행도 활성화하지 않았다. 기존 PID, steering_sign=-1,
2m 제한, Watchdog, 894m 경유지, 코너 감속, 사용자가 설정한 실행 중 3600초는 유지했다.
기존 straight_lookahead_enabled=true는 유지했다. 새 후보
straight_use_spatial_curvature=false는 기본 비활성이다. 무조건적인 조향 필터는 넣지 않았다.

## 실제 기록과 확인된 구조적 원인

읽기 전용 observe 30초 기록: local_data/drive_diagnostics/20261108T002345_077223Z.
이때 enable_drive=true였으나 실제로는 WAIT_FOR_LOCAL_PATH / NOT_READY, 목표 속도0,
로컬 경로1점, GPS 최고0.00478km/h였다. PP/Lookahead 출력이 없었으므로
현재 체감하는 주행 중 진동을 이 기록으로 확인했다고 주장하지 않는다.
정지 시 EKF X 범위0.000056m, Y 범위0.000465m. 이 수치를 주행 중 노이즈로 일반화할 수 없다.
이 기록에 남은 과거60초 제한 이벤트도 현재3600초 운행의 정지 원인으로 해석하지 않는다.

실제 기록 글로벌 경로를 MGeo/Dijkstra로 재구성했다.
A219BS010380 → A119BS010245 → A119BS010208, 894.122589m/725점.
점 간격 최소0.001m / 중앙0.893m / 최대3.533m, 링크 연결 틈0m.
최대 원본 방향 변화29.044도에는 실제 코너도 포함되므로 전부 노이즈라고 볼 수 없다.

기존 직선 확장은 raw 1m 재표본 곡률의 글로벌·로컬 최대값이 모두0.002/m 미만이어야 한다.
50km/h에서 최소56.667m의 직선 지지가 필요하며 글로벌 곡률은 통상 전방100m를 본다.
실제 경로의5m 간격 샘플에서는 이 기하 조건을 만족한 위치가0개였다.
즉 true는 사용 허용이고 실제 확장 보장이 아니다. 저속에서도 곡률 조건을 통과하지 못하면
기본 Lookahead clamp(v[m/s]×0.45, 2.5, 10)m를 사용한다(20km/h까지2.5m).
주행 중 실제 해제 원인 비율은 새 동일 주기 진단으로 확인해야 한다.

PP는 최근접 선분 투영과 arc 보간으로 목표점을 선택한다. 단순한 vertex 점프 방식이 아니다.
k=2×target_left/Ld²이므로 짧은 Ld는 위치·Yaw 변화에 민감할 수 있지만,
이 사실만으로 센서 노이즈나 목표점 불연속을 현재 진동 원인으로 단정할 수 없다.
기존47.568m 우회전 로그(steering_review_20261108.md)는 코너 포화와 출구 보정 증거이며
현재894m의 긴 직선 반복 진동에 대한 수정 전/후 증거가 아니다.

## 비교한 후보 — 기본 적용 보류

제동용 raw 1m 프로파일은 그대로 두고, 직선 판별만3m 공간 곡률로 계산하는 후보를 구현했다.
3m 양쪽 지지 여유6m를 제외하고, 나머지 신선도·오차·방향·진입 시간 보호 조건은 유지한다.
실제894m의5m 샘플에서는 arc690~730m(약45m)만 기하학적 후보가 된다.
이는 실제 확장 또는 진동 개선을 관측한 결과가 아니다.

기존 확장(raw) 대비 후보(spatial), 7경로×3초기조건=21쌍 모델 비교:

| 대표 조건 | 조향 전환 전→후 | 조향 RMS 전→후 | 횡오차 RMS 전→후 |
|---|---:|---:|---:|
| 이상적 직선 중앙 |26→26|0.02974749→0.02974939|0.02320710→0.02320621m|
| ±5mm 미세 굴곡 직선 중앙 |105→29|0.03460345→0.02919470|0.02154050→0.02210997m|

미세 굴곡에서 조향 RMS15.6% 감소지만 횡오차 RMS는0.57mm 증가했다.
21/21이 사전에 정한 오차·회복·포화 허용 기준을 통과했고,
실제 코너 구간의 Lookahead는 전부 기본값이며 회복시간 조건도 통과했다.
그러나 일부 직선의 조향 RMS가 소폭 증가해 별도 엄격 개선 조건은 실패했다.
따라서 기본 활성화하지 않았다. 모델은 이상적인 속도 추종과 가정한 조향 응답을 쓰므로
MORAI의 실제 속도·조향 성능 검증이 아니다.

결과: local_data/drive_diagnostics/steering_investigation_20261108/
geometry_comparison/geometry.json 및 classifier_comparison/validation.json.

## 추가 계측

Control은 /control/tracking_diagnostics(String JSON)에 같은 callback의 다음 정보를 남긴다:
위치·Yaw와 source stamp, 경로 revision/간격/방향 연속성, 기본·선택 PP/목표점,
기본·선택 Lookahead, 직선 mode와 fallback reason, 사용한 곡률, 수신 age,
목표/측정 속도, 실제 publish한 front_steer/accel/brake, 안전 정지 사유.
이는 제어기 입력/출력 스냅샷이며 실제 휠 반응과 같다는 뜻은 아니다.
기존 IMU yaw rate와 Ego front steer/heading도 recorder로 함께 수집한다.

새 observe는 구독·조회 전용이며 enable_drive를 바꾸거나 종료 시 정지 명령을 보내지 않는다.
기존 record/run-test의 주행 비활성 확인은 유지한다. 중복 recorder는 lock으로 거부한다.

운영자가 안전하게 정지시킨 후 다음 계획된 Control 재시작 때 계측을 적용한다.
Planning 재시작은 후보 공간 곡률 필드 수집에만 필요하다. 여기서는 실행하지 않았다.
빌드가 실행 중 Python 노드에 새 클래스를 자동 적용하지는 않는다.
전체 Autonomy 재시작 시 사용자의3600초 등 실행 옵션을 유지해야 한다(소스 기본값과 별개).

호스트에서, 사용자가 관리하는 시험을 수동 관측할 때:

```bash
docker compose exec -T autonomous bash -c 'source /opt/ros/humble/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 -B /workspace/tools/control/drive_diagnostics.py observe --duration 120'
```

기록 디렉터리를 인자로 주어 동일 주기 CSV/통계를 생성한다:

```bash
python3 -B tools/control/analyze_tracking_diagnostics.py local_data/drive_diagnostics/<기록> --output local_data/drive_diagnostics/<새_분석_디렉터리>
```

기존 recorder는 aligned.csv/JSONL/그래프도 저장한다. 새 분석은 tracking topic이 없으면
NO_TRACKING_EVIDENCE를 명시하며 진동0으로 해석하지 않는다.
같은 경로·초기조건·속도 조건에서 직선/좌회전/우회전의 계측을 비교하고,
Yaw·목표점 변화/명령변화/실제 회전의 지연과 공간 곡률·목표/실속도를 분리해야 한다.
추가적인 Lookahead나 필터 튜닝은 그 결과 뒤에 결정한다.

## 검증

Planning·Control·Localization 및 tools/control: 704 passed, 521 subtests passed.
동일 주기 계측/출력 동일성, 안전 정지 이유, 기본 곡률과 제동 속도 불변,
후보 opt-in/코너 즉시 복귀/불완전 프로파일 거부, observe 안전 경계를 포함한다.
Planning·Control colcon build 성공. Planning에 기존 tests_require setuptools 경고가 있으나 빌드 성공.
실제 MORAI 수정 전/후 주행 성능은 미검증이다. 로그 경로는 Git ignore 대상이다.
