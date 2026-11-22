# 확정 APF 정책과 실제 K-City 재평가 — 2026-11-10

확정 정책을 별도 SHADOW 검증 계층에 반영했다. 기존 운영 노드·차량 제어 코드 및 기존 상태기계 소스는 변경하지 않았다. 현재 112건에서 곡률·충돌 기준을 모두 만족한 회피 경로는 찾지 못했으므로 SHADOW STOP을 유지한다.

모든 결과는 SHADOW_ONLY, approved=false, actuation_enabled=false다. 이 문서의 기하 후보 통과와 실제 주행 승인은 별개이며 실제 승인 수는 0이다.

## 확정 정책

1. 정상 주행 기준은 기존 로컬 패스다.
2. 장애물 회피가 필요하면 APF 기반 좌우 후보를 생성한다.
3. 충돌·차량 폭·안전거리·곡률·차선 변경 가능 여부를 검증한다.
4. 모든 근거가 충족된 안전 후보가 있을 때 옆 차선으로 변경한다.
5. 장애물 통과 중에는 확인된 옆 차선을 유지한다.
6. 장애물 완전 통과와 복귀 안전성을 확인한 뒤 원래 로컬 패스로 돌아간다.
7. 회피 또는 복귀가 불가능하면 STOP한다.
8. 센서·지도·점유·차선 정보가 부족하거나 불확실해도 STOP한다.
9. STOP 이후 우회 탐색·복잡한 복구·자동 재시도를 구현하지 않는다.
10. 기존 안전 기준을 완화하지 않는다.

ConfirmedShadowPolicy는 기존 LaneManeuverPolicy의 정상 주행·변경·유지·복귀 및 안전 gate를 재사용한다. 기존 코드에 남아 있는 STOP 후 재검사와 복귀 실패 시 옆 차선 계속 유지 동작을 확정 정책에서 사용하지 않도록 제한한다.

- 내부 UNKNOWN은 사유를 보존하고 STOP으로 정규화한다.
- RETURN_REJECTED가 발생하면 옆 차선 계속 주행 대신 STOP한다.
- STOP은 해당 정책 인스턴스의 최종 상태다. 이후 입력이 좋아져도 기존 정책 핵심을 재호출하지 않는다.
- reset/resume/recovery, 대체 route 검색, 후진/재출발 기능을 추가하지 않았다.
- STOP 후 선택 경로는 비어 있고 속도 0의 정지 후보만 남는다. 실제 명령은 발행하지 않는다.
- AVOIDANCE_CHECK의 검토 중 정지 후보와 실패/불확실성으로 결정된 최종 STOP은 구분한다. 검토가 완료되어 안전 근거가 충족되면 정상 상태 전이를 진행할 수 있다.

이 계층은 pure Python 검증용이며 운영 ROS2 노드에 연결하거나 설치본을 교체하지 않았다. 기존 노드의 활성 정책을 변경했다고 보고하지 않는다.

## 곡률 개선 방법과 유지한 기준

직전 연속 경로 APF는 한 개의 compact bump 진폭을 최적화했다. 이번 진단은 같은 원본 경로 범위 안에서 횡방향 곡선 형상을 더 조절할 수 있도록 했다.

- 기존 ContinuousReference와 stable_repulsive_field, 장애물 팽창, footprint_clearances를 재사용한다.
- 5차 B-spline의 내부 6개 제어값으로 횡변위를 표현한다. 양 끝 세 개 제어값은 0으로 고정하여 횡변위·기울기·2차 미분이 끝에서 0이 되게 한다.
- 좌/우 각 두 seed(2.8m, 4m), seed당 최대 60회로 후보 생성 계산을 제한한다. 횡변위 제어값 상한은 이전 진단과 같은 4m다.
- 기존 APF 비용/인력에 최대 곡률을 줄이는 목적항을 추가한다. 목적함수는 .12*mean(control²)+mean(U_rep)+1000*peak_curvature다. 이 가중치는 진단용이며 물리적 조향 gain이 아니다.
- SLSQP가 수렴했다는 사실은 승인 조건이 아니다. 최종 경로에 기존 곡률·충돌 기준을 독립 적용한다.

최종 검사:

| 항목 | 기준 |
|---|---|
| 최대 곡률 | 기존 .1604669205 m⁻¹ 이하; 요청 .1605보다 약간 엄격한 원래 값 유지 |
| 곡률 jump | .04 m⁻¹ 이하 |
| 추가 촘촘한 곡률 변화 검사 | .05m 표본에서 변화율 .4 m⁻² 이하 |
| 차량 외곽 | 기존 half length 2.9m / half width 1.4m |
| 장애물 팽창 | 기존 반경+uncertainty+.8m |
| 최소 안전 이격 | 기존처럼 >0 |
| 시작점 | 실제 pose와 .35m 이내, 초기 외곽 충돌 시 생성 중지 |
| 진행·복귀 | 전방 진행, 원래 reference 끝점 유지 |

곡률은 기존 .1m 수준 및 .05m 수준 차분·3점 기하 추정의 큰 값을 사용했다. 더 낮게 나오는 수치만 골라 승인하지 않는다. 최적화 과정의 peak 변수는 목적함수 보조 변수이고 최종 .1604669 제한을 대체하지 않는다. 최적화 시 충돌 경계에 .001m 여유를 두지만 최종 검사는 원래 팽창 모델로 수행한다.

이 과정은 한 번의 후보 생성 단계에 포함되는 제한된 수치 최적화다. 별도의 route 우회나 STOP 이후 복구 알고리즘이 아니다. 원래 local_path와 원본 track/stamp를 수정하지 않았고 기록이 없는 경로를 붙이지 않았다.

## 동일 112건 결과

입력은 local_data/apf_independent/evaluation_final/recorded.jsonl, SHA256=4b54da7a37d28cc83e397006ff3e7532b6f13f3d6fc98d458086b3cf3909f2fd다. 원본 경로는 동일한 20m geometry 1개이며 장애물·uncertainty·motion은 각 기록 값을 그대로 사용했다. 실제 측정 정확도는 UNKNOWN이다.

| 항목 | 직전 연속 경로 APF | 이번 제한된 곡선 탐색 |
|---|---:|---:|
| 좌측/우측 대표 후보 | 99 / 99 | 99 / 99 |
| 기하 통과 / 거부 | 0 / 198 | 0 / 198 |
| 선택된 회피 프레임 | 0 | 0 |
| 대표 후보 최대 곡률 중앙값 | .43465/m | .27402/m |
| 대표 후보 전체 최대 곡률 | .43810/m | .39390/m |
| 전체 최소 이격 | +.19946m | -1.50000m |

새 후보 198개 중 184개는 충돌 검사상 이격이 양수였으나, 그중 가장 낮은 최대 곡률도 **.26109/m**로 기준 .16047/m보다 높았다. 충돌 없는 후보의 최대 곡률 중앙값은 .27309/m였다. 곡률을 줄이는 최적화가 모든 안전 지표를 개선한 것은 아니다. 일부 대표 후보 14개는 충돌했고 전부 거부했다.

| 새 대표 후보 거부 사유 | 개수 |
|---|---:|
| STEERING_LIMIT | 198 |
| OPTIMIZER_NOT_CONVERGED | 117 |
| CURVATURE_DISCONTINUITY | 92 |
| DENSE_CURVATURE_RATE_LIMIT | 92 |
| KNOWN_OBSTACLE_COLLISION | 14 |

사유는 중복된다. 81개 대표 후보에서 최적화는 수렴했지만 곡률 등 최종 검사를 통과하지 못했다. 좌/우 각 seed 2개이므로 원시 수치 시도는 총 396개이고, 위 표는 각 side의 대표 1개씩 198개에 대한 수치다. 원시 시도의 점·상태·검사값도 frames.jsonl의 attempts에 보존했다.

프레임 분류는 계속 동일하다. 99건은 좌우 후보 생성 후 거부, 5건은 MOVING_OR_UNCERTAIN_BLOCKER, 8건은 참조 경로만 반환한다. 8건을 회피 성공이나 검증된 free-space로 계산하지 않는다.

이는 한정한 후보 계열·초기 seed·계산 예산에서 기준을 만족하는 경로를 찾지 못했다는 결과다. 모든 가능한 경로의 수학적 불가능성을 증명한 것은 아니다. 기준을 올리거나 실패한 최적화를 성공으로 간주하지 않았다.

## 길이·정보 제약과 STOP 결과

이전 분석의 구조적 제약도 남는다. 경로 끝까지 20m이고 장애물 뒤 reference는 약 6.58m뿐이다. 저장 자료에는 더 긴 global path/관측 continuation이 없어 새 후보도 원본 범위 안에서만 생성했다. 곡선 표현을 바꿨으므로 이전 quintic 계열의 11.45m 수치를 새 B-spline 계열의 보편적 최솟값으로 적용하지 않았다. 실제 충돌·곡률 계산 결과로 거부했다.

지도 정합·차선 변경 허용·도로/점유·센서 검증 근거도 현재 기록에는 충분하지 않다. 따라서 기하 경로가 통과하더라도 이 기록만으로 변경을 승인할 수 없다. 이번에는 기하 후보 자체도 전부 실패했다.

확정 정책의 시간순 추적 결과:

- SHADOW STOP: 112/112건.
- 기존 정책 핵심 평가 호출: 첫 입력 1회.
- 첫 STOP 이후 핵심 재평가 호출: 0회.
- STOP 이후 새 입력 재검토·자동 해제·우회·복구 호출: 없음.
- 실제 approved=true / actuation_enabled=true: 0회.

정책 trace를 먼저 실행하고, 별도로 112개 기록을 각각 독립 실험 데이터로 사용한 오프라인 곡선 비교를 수행했다. 이 배치 수학 비교는 온라인 STOP 뒤의 재시도나 복구가 아니다. 정책 상태에서는 추가 생성기를 호출하지 않았다.

## 검증·파일·시각화

새 파일:

- edgenode_perception/apf_confirmed_policy.py: 확정 정책의 최종 STOP 제한 계층.
- edgenode_perception/apf_bounded_search.py: 기존 APF 힘·충돌 모델을 재사용하는 제한된 진단 후보 생성.
- test/test_apf_confirmed_policy.py, test/test_apf_bounded_search.py.
- tools/perception/evaluate_apf_confirmed.py, plot_apf_confirmed.py.
- 이 문서.

기존 운영 소스는 편집하지 않았다. Pure Pursuit/PID·Localization·Planning·인식·기존 APF/상태기계 등 보호 대상 151개 파일 hash 변경 0개다. 패키징·launch·운영 노드도 변경하지 않았으며 ROS2/MORAI 노드 실행·종료·재시작이나 제어 명령 발행은 수행하지 않았다.

테스트 **177 passed**(신규 9개+기존 168개). 정상 local_path 우선, 변경→유지→후미 통과→복귀→정상, 불확실성 STOP, 변경 허가 실패 STOP, 복귀 실패 STOP, STOP 이후 호출 금지, 원본 불변, 초기 충돌, 같은 곡률 기준, 실제 시작점 연결을 검증했다. 실제 주행 또는 실제 도로 안전 인증은 아니다.

산출물: local_data/apf_policy_confirmed/final/

- policy_trace.jsonl: 시간순 STOP 정책 추적.
- frames.jsonl: 동일 프레임의 직전/새 후보, 입력·원시 시도·판정.
- summary.json, candidates.csv.
- comparison.png/.svg: 같은 실제 기록의 경로와 곡률 비교. 모든 경로는 거부 후보로 표시한다. 사선 구간은 기록이 없는 reference 범위다.

상위 디렉터리의 tests.xml과 protected_check.json에 테스트·무변경 검증을 보존했다. development/probe_apf_bounded.py는 초기 수치 시험 기록이다.

재현(컨테이너, 새 output 경로):

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:/workspace/ros2_ws/src/edgenode_planning:$PYTHONPATH
/usr/bin/python3 /workspace/tools/perception/evaluate_apf_confirmed.py --records /workspace/local_data/apf_independent/evaluation_final/recorded.jsonl --output /workspace/local_data/apf_policy_confirmed/new_run
/usr/bin/python3 /workspace/tools/perception/plot_apf_confirmed.py --evaluation /workspace/local_data/apf_policy_confirmed/new_run
```

현재 실제 기록에서는 요구된 안전 경로를 확보하지 못했다. 기존 한계를 유지하고 SHADOW STOP으로 종료한다. STOP 이후 대체 경로 탐색이나 복구 기능은 추가하지 않았다.
