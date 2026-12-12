# Phase F 60 km/h 혼합 교통 추월 완료

2026-11-29 UTC 기준, 완료된 A~E와 기존 안전 기능을 유지한 통합 F Launch에서
고속 NORMAL 접근, 느린 선행 차량 추월, 추가 이동 교통 감시, RETURN 및 NORMAL
복귀를 실제 MORAI로 완료했다. 이전 중단 지점과 실패 원인은
[r138 체크포인트](s4_f_incomplete_checkpoint_r138.md)에 보존한다.

## 구현과 실패 수정

- r138 뒤의 RETURN lead 소실 처리는 이미 커밋된 공분산 포함 전방 간격이 요구
  간격을 넘은 경우에만 passed lead의 missed prediction identity를 제외한다. 현재
  raw 장애물, SceneMemory, 차체/경로/PP, 다른 모든 timed traffic 검사는 그대로
  반복하며 새 RETURN이나 횡이동 권한을 만들지 않는다.
- r142에서는 DDS drop 없이 60 km/h 접근했지만 reported-time 변환 불확실도가
  커질 때 이미 증명된 동일 lead의 종방향 전용 복구 토큰이 소실돼 ENTRY에
  진입하지 못했다. 원본 source-clock identity sigma를 provenance로 보존하고,
  동일 ID·성숙 track·motion authorized·허용 reason·동일 tracker session에서만
  기존 토큰을 유지하도록 수정했다. ENTRY의 변환 sigma 0.3 gate와 모든 실제
  rear/map/raw/controller/timed-traffic 검사는 변경하지 않았다.
- F Launch는 호스트 `net.core.rmem_max`가 8 MiB 미만이면 자식 생성 전에 실패하고,
  모든 DDS participant에 같은 UDP 8 MiB profile을 전달한다. 실제 자식 12개에서
  각각 16 MiB Linux receive socket 3개와 drop 0을 확인했다.

## 실제 MORAI 결과

두 주행 모두 같은 혼합 교통 조건에서 최소 개발 증거만 저장했다.

| 주행 | 상태 전이 | 최고속도 | 최대 제어 경로오차 | NORMAL 복귀 유지 | 충돌 | 실제 정지·복원 |
|---|---|---:|---:|---:|---:|---|
| `f_dynamic_mixed_r143_source_sigma_return_handoff` | NORMAL → AVOID_ENTRY → AVOID_HOLD → RETURN → NORMAL | 57.066 km/h | 0.1246 m | 3.003 s | 0 | 통과 |
| `f_dynamic_mixed_r144_return_handoff_observed` | NORMAL → AVOID_ENTRY → AVOID_HOLD → RETURN → NORMAL | 57.550 km/h | 0.3956 m | 3.038 s | 0 | 통과 |

두 주행 모두 `dynamic_completed=1`, 고속 NORMAL, 상황 감속, 60 km/h rear traffic
bound 및 추가 이동 차량 추적을 통과했다. 센서 비정상/latch 표본은 0이었고,
종료 후 `enable_drive=false`, 실제 정지, 브레이크 0.65, 원래 장면 복원을
확인했다. r144 뒤 12개 프로세스의 DDS socket drop과 수신 queue 잔량도 모두
0이었다.

r144 RETURN에서 lead ID 1은 42.206초에 missed가 됐고 43.265초에 source
track에서 완전히 사라졌다. 표준 ROS debug를 일회성으로 직접 관측한 결과:

- RETURN commit의 공분산 포함 보수 간격: 23.0803 m, 요구 간격: 8.0 m
- commit source age: 0.2075초
- `return_lead_handoff.ready=true`
- timed prediction 제외: passed lead ID 1만, alias 0개
- current raw/retained obstacles와 전체 body/path/PP/다른 교통 검사는 유지

그 뒤 43.551초에 NORMAL로 복귀해 r138 뒤의 마지막 RETURN 소실 대응 경로까지
실주행으로 확인했다.

## 집중 검증

- reported-time, motion confidence, warmup follow, current parallel/rear admission,
  physical forecast 및 Phase F rear speed 계약: 204 passed
- `edgenode_dynamic_overtake`, `edgenode_bringup` 선택 빌드 성공
- 원시 LiDAR, rosbag, ray/CDR 대용량 기록은 만들지 않았다. 최소 summary와
  samples만 `/workspace/local_data/s4_f_mixed_traffic_20261129/`에 보존했다.
- 커밋 가능한 최소 결과는 [F 증거 JSON](validation/s4_f_evidence.json)에 기록한다.

## 별도 후속 이슈

사용자가 Phase A와 현재 F를 직접 주행했을 때 두 버전 모두 전체 기본 경로의 곡선
구간에서 정지했다. 이 현상은 이번 혼합 교통 추월 완료 판정과 분리한다. Phase A의
완료 코드를 되돌리거나 안전 기능을 우회하지 않으며, 전체 기본 경로 안정화 단계에서
Phase A 정상 주행 로직과 현재 F 통합 로직의 차이를 별도로 비교한다.

따라서 이 문서의 완료 범위는 검증한 F 추월·복귀 시나리오다. 전체 경로 기본 주행
안정화와 추가 성능 최적화는 후속 작업이다.
