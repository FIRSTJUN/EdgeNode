# APF 보행자 후보 생성·선택: SHADOW_ONLY

## 구현 범위

기존 `pedestrian_morai_trial`의 입력·정지 유지 정책·기하 제약·Path 출력 인터페이스를 유지하고 APF 생성기를 연결했다. 기존 고정 ±1.8m 후보 함수 `preview_paths`는 기존 회귀/비교용으로 보존했다. 현재 시험 정책의 후보는 `apf_shadow.generate`가 생성한다.

**선택은 미승인 기하 후보의 선택이다.** `actuation_enabled=false`, `avoidance_available=false`, 목표 속도 0, `STOP_HOLD`를 항상 유지한다. 교정·거리·속도·TTC와 도로 영역을 승인하지 않았다. 기존 Localization/Planning/Control 소스·설정, 운영 `/ctrl_cmd`와 주행 토픽은 이번 작업에서 변경하지 않았다. 운영 MORAI/ROS2/기존 시험 노드를 재시작하지 않았다.

## APF 알고리즘

1. Planning 로컬 경로의 map XY를 기준으로 0.1m 간격의 호길이·접선·법선을 구한다. 원래 경로 자체는 수정하지 않는다. 예산은 경로 2,000점, 최대 200m, 장애물 64개다. 입력의 비유한 값·퇴행·간격 오류는 거부한다.
2. 차량 앞의 경로를 막는 추적 물체와 6초 동안 경로로 접근하는 물체를 검토한다. 정지 상태가 아니거나 불확실하면 회피 후보를 제거한다. 미승인 융합의 경우, 유효한 위치/속도 fit과 camera association이 있는 저속 물체만 `STATIONARY_CANDIDATE`로 기하 계산할 수 있다. 이 임시 라벨은 원래 pedestrian/risk UNKNOWN을 변경하지 않는다.
3. 각 방해물의 호길이에 중심을 둔 compact quintic smoothstep 변위 기저를 만든다. 전·후 최대 15m 구간에서 상승·복귀하며 끝단 변위·1차·2차 미분은 0이다. 접근/복귀 공간이 3m 미만이면 거부한다. 실제 곡선 기준 경로의 보간 이음부나 다중 장애물 기저의 max 이음부까지 C2라고 보증하지 않는다.
4. `q(s)=reference(s)+normal(s)*basis(s)*a`를 사용한다. 좌/우 각각 0.7m, 1.7m 두 seed를 두며 변위는 최대 2m다. `U_attr=.12*a²`와 각 장애물에 대한 `mean(25*max(1/d-1/5,0)²)` 반발 포텐셜의 합을 줄인다. d는 객체 반경·불확실성·여유를 뺀 거리이며 수치 발산을 막기 위해 .15m 아래를 제한한다. 제한된 gradient와 backtracking으로 최대 60회 탐색한다.
5. 전진 호길이를 고정해 일반적인 자유 2D APF의 제자리 회전/역행을 억제한다. 좌우·다중 seed, 반복 예산, 충돌 검사를 함께 사용한다. **전역 해 존재나 국소 최소점 탈출을 보장하지 않는다.** 잔여 충돌·반복 한도·전진 실패는 정지로 처리한다.
6. 각 후보의 조향 환산 곡률 한계 `tan(.7*.610865)/2.84`, 표본 곡률 변화, 알려진 장애물 간격, 복귀 형상을 검사한다. 기존 반길이 2.8m·반폭 1.3m footprint에 표본 여유 .1m를 더한 직사각형과 객체 최소 반경 .35m+불확실성+여유 .8m로 간격을 계산한다. 기존의 더 보수적인 원형 footprint 비교 함수는 legacy preview에 남아 있다.
7. 오프라인 API에 도로 polygon을 제공하면 footprint 내부 격자까지 검사한다. 이는 표본 검사이며 연속 swept-volume/차선 침범을 증명하지 않는다. 현재 ROS 노드에는 승인된 도로 polygon/전체 점유 입력을 연결하지 않았다. 따라서 성공한 기하 후보도 항상 `approved=false`, `ROAD_AND_PERCEPTION_UNVERIFIED`다. 더 큰 물체 크기/누락 물체도 미검증이다.
8. 기하 검사를 통과한 후보 중 potential+curvature 점수가 작은 쪽을 자동 선택한다. 이전 방향이 계속 유효하고 점수가 새 최솟값의 1.15배+.02 이하이면 유지해 좌우 진동을 줄인다. 방향을 사용자가 선택하는 파라미터는 없다. 실제 차량의 동적 조향률·프레임 간 경로 변화 안정성은 별도 검증이 필요하다.

중앙을 막는 보행자는 2m 제한과 보수적 간격 때문에 양쪽 모두 거부될 수 있다. 안전 여유나 경로 이탈 제한을 낮춰 통과시키지 않았다.

## 이동·불확실·복귀 처리

- 경로로 접근/횡단하는 이동 또는 불확실 보행자는 후보 없이 정지 유지한다. 회피 후보 선택 뒤 움직이기 시작하는 상황도 테스트했다.
- 입력 수신 시각과 메시지 원본 stamp, frame 일치를 .5초 한도로 확인한다. 데이터 중단 시 선택/후보 Path를 비운다.
- 물체가 관측되지 않으면 시각화의 선택 경로는 원래 기준 XY 경로로 돌아간다(`REFERENCE_GEOMETRY_ONLY`). 이는 실제 장애물 소멸/횡단 완료나 출발 허가가 아니다. 정지 유지와 UNKNOWN 차단은 계속된다.
- 기존 Pure Pursuit/PID는 변경하지 않았다. 선택 경로를 Control에 연결하지 않는다. 기존 2단계 정지 수신 시험도 선택 경로를 받지 않고 빈 Path와 속도 0만 받는다. APF 전용 launch는 1단계만 실행하며 Control을 시작하지 않는다.

## 실제 기록·합성 시험 결과

| 구분 | 결과 | 검증 범위 |
|---|---|---|
| 합성 정지 보행자, 직선 40m, 물체 (20,.9)m | 우측 자동 선택. 좌우 대칭 배치 시 좌측 선택 | 기하·알고리즘만. 실제 거리/도로 승인 아님 |
| 합성 중앙 보행자/다른 장애물/좁은 polygon | 양쪽 거부, STOP_HOLD | 충돌·공간 부족 처리 |
| 합성 이동·불확실·회피 중 이동 시작 | 후보 제거, 속도 0 유지 | 실제 감속/제동 응답 검증 아님 |
| 합성 무장애물/관측 소실 | 기준 경로 표시로 복귀, 출발 차단 | 실제 차량 복귀 주행 검증 아님 |
| 기존 실제 MORAI 기록 112건 재생 | 99건에서 좌우 후보 생성, 선택 0건 | 실센서 기록 기반 오프라인 재생 |
| 현재 ROS 입력 12초 관측 | 상태 120건, 입력 수신 0, 후보 0, 모두 STOP_HOLD/actuation=false | 실시간 후보 생성은 미확인 |

실제 기록의 99건 양쪽 후보는 모두 STEERING_LIMIT, CURVATURE_DISCONTINUITY, KNOWN_OBSTACLE_COLLISION으로 거부됐다. 5건은 이동/불확실 물체 차단, 8건은 입력 신선도 차단이었다. 곡률·공간 거부를 완화하지 않았다. 기록 재생은 원래 map path/odom/추적 좌표와 timestamp를 사용했으며 장면이나 보행자 속도를 조작하지 않았다.

실시간 `/perception/pedestrian_fusion_diagnostics`의 `ros2 topic info --verbose --no-daemon` 결과 publisher count=0, 기존 trial subscriber=1이었다. 토픽 이름만 존재한다고 유효 입력으로 처리하지 않았다. 이 작업에서 누락된 운영 인식 노드를 임의 시작/재시작하지 않았다.

기록:
- `local_data/pedestrian_validation/apf_shadow/live_01/{status.jsonl,summary.json}`
- `local_data/pedestrian_validation/apf_shadow/record_replay_01/{status.jsonl,summary.json}`
- `local_data/pedestrian_validation/apf_shadow/synthetic_stationary.json`
- `local_data/pedestrian_validation/apf_shadow/comparison.png`: 합성 자동 선택과 실제 기록의 거부 후보 비교

## 실행·RViz

분리 설치는 `/tmp/edgenode-apf-shadow-install`이다. 운영 설치와 기존 `/tmp/edgenode-morai-trial-install`을 덮어쓰지 않았다. 컨테이너에서:

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-apf-shadow-install/setup.bash
# 기본값: 비활성, 노드를 시작하지 않음
ros2 launch edgenode_perception pedestrian_apf_shadow.launch.py
# 기존 운영/시험 노드와 다른 이름·출력으로 SHADOW_ONLY 실행
ros2 launch edgenode_perception pedestrian_apf_shadow.launch.py enabled:=true
ros2 topic echo /pedestrian_test/apf/status
```

실행 중인 APF 노드가 없다면, 60초 이하의 자동 종료 관측 도구도 사용할 수 있다. 전용 launch와 이 도구를 동시에 실행하지 않는다.

```bash
python3 /workspace/tools/perception/check_apf_shadow.py --duration 12 \
  --output /workspace/local_data/pedestrian_validation/apf_shadow/new-live
```

RViz에서 설치된 설정 파일을 연다. 기존 RViz 설정은 바꾸지 않았다.

```bash
rviz2 -d /tmp/edgenode-apf-shadow-install/edgenode_perception/share/edgenode_perception/rviz/pedestrian_apf_shadow.rviz
```

Fixed Frame=map, View Target=base_link. 기준 경로는 흰색, 좌 후보 주황, 우 후보 보라, 선택 후보 하늘색이다. 입력 경로와 추적 모두 map XY로 투영하고 표시 z=0이며 지형 높이/3D 교정 검증이 아니다.

- `/pedestrian_test/apf/reference_path`
- `/pedestrian_test/apf/candidate_left`
- `/pedestrian_test/apf/candidate_right`
- `/pedestrian_test/apf/selected_path`

미승인·충돌 후보도 분석 목적으로 표시된다. 하늘색은 제어 승인 표시가 아니다. 상태의 `selection_status`, `reason`, 각 후보 `geometry_feasible`, `known_obstacle_clearance_m`, `rejection_reasons`, `approved`를 함께 확인한다. Path는 상위 Planning 원본을 수정하지 않는다.

기존 일반 trial launch를 새 설치에서 별도로 실행하면 출력은 기존 `/pedestrian_test/*`이며 위 RViz Topic의 `/apf`를 제거해야 한다. 이미 실행 중인 일반 trial 노드를 재시작할 필요는 없다.

실제 기록의 오프라인 재현:

```bash
python3 /workspace/tools/perception/replay_apf_shadow.py \
  --events /workspace/local_data/pedestrian_validation/scene_evaluation/live_gated/events.jsonl \
  --output /workspace/local_data/pedestrian_validation/apf_shadow/new-replay
```

## 변경 파일·검증

추가: `edgenode_perception/apf_shadow.py`, `launch/pedestrian_apf_shadow.launch.py`, `rviz/pedestrian_apf_shadow.rviz`, `test/test_apf_shadow.py`, `tools/perception/check_apf_shadow.py`, `tools/perception/replay_apf_shadow.py`, 이 문서.

수정: `morai_trial.py`(APF 정책 연결/자동 선택 상태), `morai_trial_node.py`(reference/selected 시각화 출력·별도 노드명), `test/test_morai_trial_ros.py`(무장애물 기준 경로 복귀·제어 미전달 검증), `setup.py`(RViz 설치), 기존 trial 보고서(후속 문서 링크).

전체 회귀 **934 passed, 4 skipped, 511 subtests passed**, 15.37초. APF 순수 알고리즘 20개 신규 테스트와 시각화/제어 분리 ROS 테스트를 포함한다. 기존 Matplotlib Axes3D 경고 1건이 있다. 결과 파일 `apf_shadow/regression.txt`. 분리 Perception colcon 빌드 성공(1 package, .68s). ROS Control/morai_ros2_msgs 의존성은 기존 설치를 사용했다. 실제 회피 주행 또는 실제 감속/제동은 수행하지 않았다.

## 실제 제어 전에 필요한 조건

1. 실제 융합 진단 입력 복구 확인과 교정·거리·속도·TTC의 실제 기준값 검증. 미승인 candidate-motion은 확정 보행자 상태가 아니다.
2. 차선·도로·반대 차선·전체 장애물 점유의 좌표계/신선도/범위 승인과 연속 swept-volume 검증. 도로 polygon 표본 검사만으로 승인하지 않는다.
3. 실제 로컬 경로의 접선/곡률·차량 동역학·조향률·제동 지연 검증. 현재 실제 기록에서 거부된 곡률/공간 문제 해결.
4. 횡단 완료 근거·재출발 dwell·센서 누락·회피 중 이동 전환·최소 실측 여유 거리 및 완전 복귀 검증.
5. 별도 격리 MORAI 환경에서 단계별 시험 근거를 확보하고 제어 연결을 별도로 개발·검토. 현재 3단계 잠금은 유지하며 시험 경로를 운영 토픽으로 재매핑하지 않는다.
