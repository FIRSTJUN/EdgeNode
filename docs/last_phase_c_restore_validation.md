# Last Phase C 복원 및 실제 MORAI 검증

- 기준선: `Last`의 `1575e77`
- 복원 원본: Phase C 완료 커밋 `0d54376`
- 제어권: `/dynamic_tracking/tracks`만 발행하며 차량 제어 토픽은 발행하지 않음
- 입력: `/perception/lidar_frame`, `/localization/odometry`
- SDK 객체 정보: actor 배치와 사후 정확도 평가에만 사용했으며 추적 입력에는 사용하지 않음

## 복원 범위

`kinematics.py`, `tracker.py`, `vehicle_observation.py`,
`stationary_hypothesis.py`, `ego_history.py`의 핵심 알고리즘 blob은
`0d54376`과 동일하다. 구형 `normal_node.py`, 구형 planning 진입점,
`static20_experiment` 의존성 및 구형 C launch는 제외했다. 현재 A/B launch를
포함하고 C 노드만 추가하는 `s4_modular_abc.launch.py`를 사용한다.

현재 A Localization은 교체하지 않았다. LiDAR source timestamp에서 pose와
odometry twist를 보간하도록 허용 간격을 0.2초로 명시했으며, 모든 실제 시험의
source-time pairing 준비율은 1.0이었다.

## 실제 MORAI 결과

| 조건 | 결과 | 핵심 수치 |
|---|---|---|
| 정차 차량 | 통과 | 87/87 `STATIC`, ID 1개, 위치오차 p95 0.295 m |
| 약 5 km/h | 통과 | 74/74 `MOVING`, ID 1개, 속도오차 p95 0.110 m/s |
| 약 10 km/h + 0.74초 가림 | 통과 | 유효 45/47 대응, 동일 ID 유지, 위치오차 p95 0.268 m |
| 약 15 km/h | 통과 | 55/55 `MOVING`, 동일 ID, 속도오차 p95 0.737 m/s |
| 복수 이동 차량 | 통과 | 두 차량 51/51씩, ID 1·2 유지, 속도오차 p95 0.355/0.337 m/s |
| 정차→출발→정차 | 통과 | 동일 ID에서 `STATIC` 26 → `MOVING` 40 → `STATIC` 52 표본 |
| Ego 5 km/h + 정적 차량 | 통과 | 159/159 `STATIC`, 동일 ID, 오인식 0, 속도오차 p95 0.0115 m/s |

모든 통과 시험에서 충돌은 0이었고, 시험 actor는 제거했으며 원래 mission
parameter와 Ego 위치를 복원했다. Phase C 추가 상태에서도 B 선택 상태는
`NORMAL`로 유지되었다.

## 후속 연동

C 분류를 B의 신규 정적 회피 대상 선정에 연결한 인터페이스와 A/B/C 실제
주행 결과는 `docs/last_phase_bc_integration_validation.md`에 기록한다.
