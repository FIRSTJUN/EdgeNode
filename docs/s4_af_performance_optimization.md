# A~D 실주행 성능 최적화 완료

기준은 Phase D 완료 커밋 `3a3711b`다. A/B/C/D 안전 기준과 독립 실행 구조를 유지하고, 동일 MORAI Case2 조건에서 실제 병목만 수정했다. 최종 재현 설정은 `config/s4_d/planning_optimized_af.yaml`과 `config/s4_d/tracking_optimized_af.yaml`이다.

## 병목과 수정

- D PP rollout이 각 후보·시간 스텝에서 같은 immutable 지도/경계 swept-body 검사를 반복했다. admission의 전체 exact 검사를 통과한 경로에 한해 `CertifiedPathCorridor`를 한 번 만들고, 같은 지도·차체·경로 문맥의 PP rollout에서는 corridor가 완전히 덮는 immutable 검사만 생략한다. 현재 LiDAR 장애물, tracking, 조향, 차체, 횡가속도 검사는 그대로 실행한다.
- kinematic recovery가 직전 3개 exact source의 고정 1.8/0.9초 계산을 매 발행마다 다시 만들었다. 과거 exact source 결과만 최대 64개 캐시한다. 현재 source 계산, 0.15 precision 기준, source timestamp와 회복 검증은 바꾸지 않았다.
- time-HOLD 뒤 PP rollout만 통과하면 reacquisition을 끝내던 순서를 고쳤다. 이제 live traffic을 포함한 전체 planning validation이 통과해야 해제한다. transient live conflict 동안에는 committed path를 보존하고 0속도로 새 source 재검증을 기다린다. 측정 충돌·차체·경로·추적 오류의 기존 terminal 동작은 유지한다.
- 0.60 m 후보가 두 실주행에서 preparation 대비 약 0.69 m의 live 예측 간격 감소를 보였다. hard 0.7 m와 live 0.4 m 기준을 낮추지 않고 repeated-view 선택 reserve를 0.15 m에서 0.35 m로 올렸다. 동일 지도·차체·곡률·PP·rear·timed-traffic 검증을 통과한 최소 후보 0.75 m가 최종 선택됐다.

## 동일 조건 전후 측정

단위는 ms이며 중앙값 / p95다. baseline은 `baseline_case2_r1`, 최종은 `optimized_case2_r11_reserve`와 연속 재현 `optimized_case2_r12_reserve_repeat`이다.

| 실시간 구간 | baseline | r11 | r12 |
|---|---:|---:|---:|
| retained NORMAL safety | 32.68 / 41.16 | 31.23 / 47.53 | 32.70 / 47.07 |
| path safety | 3.19 / 4.44 | 3.02 / 4.65 | 3.26 / 4.93 |
| PP rollout | 26.97 / 32.99 | 19.60 / 24.60 | 20.02 / 25.27 |
| timed traffic | 10.98 / 14.39 | 10.67 / 14.43 | 11.03 / 15.01 |

PP rollout 중앙값은 약 26%, p95는 약 24% 감소했다. corridor 생성 때문에 1회 admission 총 시간은 141.62 ms에서 204.39/208.45 ms로 늘지만, 이후 매 주기 절감으로 짧은 시간 안에 상쇄되며 두 최종 주행에서 source 안전 정지 없이 완주했다.

동일 길이의 첫 15초 drive 구간에서 dynamic planner CPU는 99.42%에서 99.56%로 사실상 같고 RSS도 301.5 MiB에서 301.6 MiB로 같았다. planner는 1개 코어를 계속 사용하지만 처리 지연 감소로 live validation 여유가 증가했다. 측정 주행의 카메라/LiDAR/ego/sensor-state는 각각 27.64/9.11/36.76/52.27 Hz였고 baseline 27.51/9.22/36.92/53.00 Hz와 동등했다. `nvidia-smi`는 NVML `Unknown Error`로 GPU utilization을 제공하지 못했으며, 이 스택의 최적화 경로는 CPU/GEOS 기반이다.

## 최종 MORAI 결과

두 번의 연속 최종 주행 모두 `NORMAL → AVOID_ENTRY → AVOID_HOLD → RETURN → NORMAL`을 완주하고 실제 정지, brake ACK, 원위치 복원을 통과했다.

| 결과 | r11 | r12 |
|---|---:|---:|
| 선택 offset | 0.75 m | 0.75 m |
| live 예측 최소간격 | 0.822 m | 0.563 m |
| 최대 제어 경로오차 | 0.086 m | 0.087 m |
| 최고속도 | 20.32 km/h | 20.38 km/h |

개발 주행에는 rosbag, LiDAR 원본, ray/CDR을 기록하지 않았다. 최소 summary와 samples만 `local_data/s4_d_fixed_sensor_20261120/performance_optimization_20261128/` 아래에 보존했다.

## 검증

- 최적화·안전 집중 테스트: 90 passed
- A/B/C 및 공통 안전 대표 테스트: 142 passed
- `edgenode_dynamic_overtake` 단일 패키지 빌드 성공
- 상세 핵심 수치: `docs/validation/s4_af_performance_optimization.json`

이 범위에서 A~D 성능 최적화를 완료한다. 다음 단계는 별도 커밋의 Phase E다.
