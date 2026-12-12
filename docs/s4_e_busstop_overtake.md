# Phase E 버스정류장 추월 완료

Phase D 완료와 A~D 성능 최적화 기준을 유지한 채, D의 추월·복귀 경로와 B/C의 정적 장애물·추적 기능을 E 전용 Launch와 설정에서 재사용했다. 실행 진입점은 `s4_e_busstop.launch.py`, 추적 설정은 `config/s4_e/tracking_busstop_optimized.yaml`이다. 기본 A/B/C/D Launch와 안전 한도는 변경하지 않았다.

## 구현 범위

- 버스 크기의 정차 차량이 LiDAR에서 차체·끝면·노면 조각으로 분리될 때 동일 정적 차체로만 이어지는 bounded 연속성 처리를 추가했다.
- E 프로필에서만 최근 정적 소유자와 최대 8프레임의 새 표면을 제한적으로 연결한다. 시간·속도·분산·공간 조건을 벗어나거나 `MOVING`/미해결 동적 상태이면 기존처럼 추월 허가를 거절한다.
- 부분 축 관측의 E 전용 유예는 최대 0.8초, 최근 정적 소유자 연결은 기존 정적 identity grace 0.6초 안으로 제한했다. 원시 장애물 형상, 현재 충돌 검사, 후방 검사, 조향·차체·횡가속도 안전 검사는 그대로 실행한다.
- 진입 후보 결과의 불필요한 복사와 버스정류장 native clearance headroom을 정리하고, 시험기는 기존 단일 제어 발행·실제 actuator ACK·정지·장면 복원 절차를 그대로 사용한다.

## 실제 MORAI 결과

동일 링크에서 시작점과 장애물 위치를 바꾼 두 배치를 `--minimal-evidence`로 연속 검증했다.

| 주행 | 시작/장애물 station | 상태 전이 | 최고속도 | 최대 제어 경로오차 | 충돌 | 정상 복귀 유지 | 실제 정지·복원 |
|---|---:|---|---:|---:|---:|---:|---|
| `e_bus_equivalent_r30` | 6.080 / 36.155 m | NORMAL → DETECT → AVOID_ENTRY → AVOID_HOLD → RETURN → NORMAL | 19.805 km/h | 0.066 m | 0 | 3.033 s | 통과 |
| `e_bus_equivalent_r33_variation` | 5.960 / 35.800 m | NORMAL → DETECT → AVOID_ENTRY → AVOID_HOLD → RETURN → NORMAL | 19.809 km/h | 0.083 m | 0 | 3.012 s | 통과 |

두 주행 모두 return commit 1회, `MORAI_BUS_STOP_EQUIVALENT_STATIC_OVERTAKE_RETURN`, 실제 supervised stop, final stop, 원래 장면 복원을 확인했다.

## 실패 수정 요약

- 복귀 중 차체 표면 ID가 한 프레임 바뀌며 정적 소유권이 끊기던 문제를 E 전용 최근 소유자 연결로 수정했다.
- 버스 차체의 긴 표면 조각이 3프레임보다 오래 유지되던 경우를 최대 8프레임의 bounded surface reacquisition으로 수정했다.
- 한 번 건너뛴 partial-axis source와 0.23초 새 표면 인계를 각각 E 전용 0.8초 partial grace와 기존 0.6초 정적 identity grace 안에서 처리했다.
- 허용 범위 밖 source gap, 9번째 표면 프레임, 과속 표면, moving/unresolved 상태가 거절되는 음성 경계 테스트를 함께 유지했다.

## 검증과 데이터

- E 변경 및 D 안전 계약 집중 테스트: 42 passed
- `edgenode_dynamic_overtake`, `edgenode_static20_experiment`, `edgenode_bringup` 선택 빌드 성공
- 개발 주행은 rosbag, LiDAR 원본, ray/CDR을 만들지 않았다. 최소 summary와 samples만 `/workspace/local_data/s4_e_busstop_20261128/`에 보존했다.
- 커밋 가능한 핵심 결과는 `docs/validation/s4_e_evidence.json`에 요약했다.

이 결과로 Phase E를 완료한다. 다음 단계는 별도 커밋의 Phase F 60 km/h 혼합 교통이다.
