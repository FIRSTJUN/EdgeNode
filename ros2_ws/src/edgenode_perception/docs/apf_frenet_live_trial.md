# 실제 MORAI 센서 기반 Frenet APF 실험 준비·관측 보고

2026-11-10, K-City. **실제 보행자가 검출되는 장면은 아직 확보하지 못했으므로 회피·복귀 실험은 미완료다.** 아래 결과는 실제 센서 관측이며 합성 장애물을 넣지 않았다. 보행자를 배치하지 않았다고 단정하는 결과도 아니다.

## 현재 차량과 경로

- map 차량 위치 약 (13.75735, 1100.42669)m, 진행 방향 1.07144rad(약 61.39°).
- 현재 링크 `A219BS010380`, map match `MATCHED`.
- 기존 로컬 패스 22점, 길이 20m. 변경하거나 재발행하지 않았다.
- 수신 글로벌 경로 725점, 전체 약 894.123m. 차량 최근접 위치부터 앞으로 약 807.205m가 남아 있다.
- 같은 수신 경로에서 30/40/50m 참조 구간 모두 확보했다. 현재 로컬 패스와의 최대 기하 차이는 약 0.03012m 이내다.
- 새 구간은 map 좌표에서 기존 글로벌 polyline 내부를 보간한 것이다. 외삽·임의 직선 연장·지도 변경 허가 추정은 하지 않았다. 일치하는 기하는 차선 변경 허가나 점유 검증을 대신하지 않는다.
- 원래 20m 로컬 패스는 별도로 보존한다. 긴 참조에서의 복귀 대상은 동일 수신 글로벌 경로의 전방 연속 구간이다. 현재 20m 종점으로 차량을 되돌리는 경로가 아니다.

## 실제 센서 관측

40초씩 두 번 유한 시간 관측했다. 기존 카메라·LiDAR·위치·로컬/글로벌 경로 발행자는 동작 중이었다. 기존 `/perception/pedestrian_fusion_diagnostics` 발행자는 0개였으므로 기존 `PersonDetectorNode`, `PedestrianFusionNode` 구현을 별도 이름과 `/shadow/apf_frenet_live/*` 토픽으로 재사용했다. 운영 소스 코드는 변경하지 않았다.

| 항목 | capture_01 | capture_02 |
|---|---:|---:|
| 실제 카메라 메시지 | 1199 | 1199 |
| 실제 LiDAR 메시지 | 372 | 370 |
| YOLO 고유 추론 | 143 | 144 |
| person이 검출된 추론 | 0 | 0 |
| 처리된 카메라–LiDAR 쌍 | 143 | 144 |
| 시간쌍 절대 차이 최대 | 0.0610001s | 0.0610001s |
| 시간쌍 절대 차이 중앙값 | 0.0220001s | 0.0230000s |
| 실제 보행자 트랙 | 0 | 0 |

모델은 연결되어 있고 `NO_DETECTIONS`를 출력했다. LiDAR 변환은 `EXACT_STAMP`, 점군 처리 `VALID`였다. 시간쌍은 기존 0.1s 기준 안이지만 이것만으로 person 위치 연결·거리 정확도가 검증된 것은 아니다. 시간쌍 수를 보행자 융합 성공 수나 인식 정확도로 표현하지 않는다.

카메라 CameraInfo는 width/height=0, K=0으로 유효한 내참수가 아니었다. 기존 파일의 candidate 교정값을 그대로 사용했고 `calibration_verified=false`를 유지했다. calibration/distance/velocity/TTC 검증 증거가 없으며, 최종 위험 판단은 UNKNOWN이다. 보행자가 향후 검출되어도 이러한 증거를 임의 VERIFIED로 바꾸지 않는다.

## 30/40/50m 비교

두 기록 각각 79개의 서로 다른 detector source 시점 snapshot을 평가했다. capture_02의 원시 추론 144개 모두는 events.jsonl에 있으며 snapshot 수와 구별한다.

| 요청 길이 | 실제 경로 확보 | 좌/우 회피 후보 | 곡률 / 외곽 이격 | 복귀 판정 | 정책 |
|---|---|---|---|---|---|
| 30m | 79/79 snapshot | 0 / 0 | 측정 대상 없음 | 미검증 | UNKNOWN / STOP |
| 40m | 79/79 snapshot | 0 / 0 | 측정 대상 없음 | 미검증 | UNKNOWN / STOP |
| 50m | 79/79 snapshot | 0 / 0 | 측정 대상 없음 | 미검증 | UNKNOWN / STOP |

거부 사유는 `NO_YOLO_PERSON_DETECTION`, `NO_VALID_OBSERVED_PEDESTRIAN`이다. 최초 검출 거리와 APF 반발력은 **null/UNKNOWN**이며 0m 또는 0N이라고 기록하지 않았다. 이번 결과로 Frenet 생성기가 실제 보행자 회피에 실패했다고 판단할 수도 없다. 아직 입력 보행자 장면을 확보하지 못했다.

## 구현한 실험 파이프라인

1. `tools/perception/observe_apf_frenet_live.py`: 최대 60초의 센서·경로·운영 상태 관측. 기존 YOLO/융합 클래스 재사용, 첫/마지막 카메라 저장, 입력 events와 snapshot 저장. 발행자 목록을 검사하여 SHADOW 외 경로·속도·제어 발행을 막는다. 자신의 임시 관측 노드만 정상 종료한다.
2. `edgenode_perception/apf_live_reference.py`: map 좌표·차량 방향·현재 로컬 패스 일치를 확인하고 수신 글로벌 경로 안에서만 30/40/50m 구간 추출. 역방향·분기 모호성·부족한 길이·다른 경로는 거부한다. 차선 허가는 항상 UNKNOWN이다.
3. `tools/perception/evaluate_apf_frenet_live.py`: 실제 기록만 오프라인 재평가한다. freshness 0.5s, 시간쌍 0.1s, person 관측을 확인한 뒤 기존 `generate_curvature_constrained`를 호출한다. 검증되지 않은 센서 위치는 기하 진단으로만 취급하며 실제 승인과 policy_action은 항상 false/STOP이다. 프레임별 독립 재평가는 STOP 이후 온라인 재탐색이 아니다.
4. `test/test_apf_live_reference.py`: 세 길이 확보·불변 입력·부족 길이 외삽 금지·좌표계/방향/다른 경로 거부 테스트.

실제 보행자가 관측되면 APF 벡터와 크기는 map 좌표에서 기존 `stable_repulsive_field`로 계산한다. 기존 APF 비용을 사용하는 Frenet 좌/우 후보와 각 거부 사유를 저장한다. 최초 YOLO source 시각, 그 source에 연결된 LiDAR 거리, 최초 융합 거리도 분리한다. 픽셀 검출만으로 거리를 만들지 않는다. 보행자가 기존 20m 로컬 패스 밖에 있으면 짧은 horizon의 비충돌을 전체 경로 비충돌로 해석하지 않고 긴 참조에 대한 투영도 별도 기록한다.

기존 곡률 생성 상한 0.1604669m⁻¹, 차량 반길이 2.9m·반폭 1.4m, 팽창 장애물 반경 및 충돌 검사, 완전 통과 후 복귀 조건을 유지한다. 데이터가 불확실하면 실제 승인하지 않는다. 생성기는 그대로 재사용했으며 새 최적화나 안전 기준 완화를 추가하지 않았다.

## 차량이 움직이지 않는 이유

SHADOW 도구는 `/ctrl_cmd`, 운영 경로, 목표속도를 발행하지 않는다. 따라서 후보를 계산해도 차량을 움직이지 않는다.

별도로 **기존 운영 Planning도 비활성 상태**였다:

- `/planning/state = GLOBAL_PATH_READY`
- `/planning/drive_status = DISABLED`
- `/planning/fsm_state = READY`
- `/planning/target_speed = 0`
- 수신한 기존 `/ctrl_cmd`: `longl_cmd_type=1`, `accel=0`, `brake=0.65`, `front_steer=0`.
- 기존 `/pedestrian_test/status`: SHADOW_ONLY, actuation_enabled=false, STOP_HOLD. EMERGENCY_STOP·STALE_OR_MISSING_INPUT·TTC_OR_RISK_UNKNOWN·PERCEPTION_ACCURACY_UNVERIFIED·ROAD_BOUNDARY_AND_OCCUPANCY_UNVERIFIED가 출력됐다.

즉 정지는 SHADOW 때문만이 아니다. 기존 주행 비활성화와 제동 명령도 관측됐다. 이 보고서는 그 비활성화/비상정지의 최초 원인을 추가로 확정하거나 브레이크 필드와 차량 상태의 응답 관계까지 검증한 것은 아니다. 운영 설정·정지 조건·제어 코드를 변경하거나 해제하지 않았다. capture_01에서는 MORAI 메시지 Python 환경이 없어 제어 명령을 읽지 못했고, capture_02에서 설치 환경을 읽어 이 값을 확인했다. 노드를 재시작한 것이 아니다.

## 시각화와 재실행

최종 실제 관측 자료: `local_data/apf_frenet_live/verified_02/`.

- `summary.json`: 길이별 확보·인식·후보·검사 결과 및 기존 제어 상태.
- `frames.jsonl`: 실제 관측과 길이별 결과·거부 사유.
- `comparison_30m.png`, `comparison_40m.png`, `comparison_50m.png`: 원래 20m 로컬 패스, 확보한 글로벌 참조, 현재 STOP 사유. 보행자·회피 경로가 없으므로 가짜 점/선을 그리지 않았다.
- `capture_01/`, `capture_02/`: 원시 events.jsonl, snapshots.jsonl, 첫/마지막 실제 카메라, 발행자 목록.
- `capture_time_pair_summary.json`: 실제 시간쌍 통계.

보행자 배치 완료 후 새 디렉터리에 기록하는 명령:

```bash
docker exec edgenode-autonomous-1 bash -c '
  source /opt/ros/humble/setup.bash &&
  source /workspace/ros2_ws/install/setup.bash &&
  PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:$PYTHONPATH \
  python3 tools/perception/observe_apf_frenet_live.py \
    --duration 40 --output local_data/apf_frenet_live/pedestrian_capture_01'

docker exec -e PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception \
  edgenode-autonomous-1 python3 tools/perception/evaluate_apf_frenet_live.py \
    --capture local_data/apf_frenet_live/pedestrian_capture_01 \
    --output local_data/apf_frenet_live/pedestrian_evaluation_01
```

출력 디렉터리는 기존 기록을 덮어쓰지 않는다. 위 명령은 별도 SHADOW 관측만 실행하며 운영 노드 재시작·파라미터 변경·차량 제어를 하지 않는다.

경로는 volatile 발행이지만 latched 경로에도 대응하려고 두 QoS 수신을 등록했다. transient-local 구독에 DURABILITY 경고가 표시됐으나 volatile 구독으로 두 경로가 약 20Hz로 정상 수신됐다. 경고를 경로 미수신으로 오인하지 않는다.

## 검증과 남은 조건

기존 184개와 신규 4개, 총 **188개 테스트 통과**(4.32초). 기존 보호 대상 151개 파일의 SHA256이 모두 동일하다. `tests.xml`, `protected_check.json`에 저장했다. 운영 노드/MORAI를 종료·재시작하지 않았고 Pure Pursuit/PID/YOLO/LiDAR 운영 코드는 변경하지 않았다. 별도 SHADOW 관측 소스와 기록 도구만 실행했다.

다음 단계에는 실제 정지 보행자 배치 완료와 관측 장면 확보가 필요하다. 이후 YOLO person–LiDAR 연결, 위치/거리 정확도, 정지 속도 및 로컬/긴 참조 경로 차단 여부를 확인해야 한다. 카메라 교정·거리/속도 검증, 차선 변경 허가·인접 차선·점유·안전 복귀 검증도 남아 있다. 곡률/충돌 기하 검사를 통과하더라도 별도 주행 승인으로 사용하지 않는다. 저속 MORAI 주행 연결은 이번 작업 범위에 포함하지 않으며, 조건이 부족하면 STOP을 유지한다.
