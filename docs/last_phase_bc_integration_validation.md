# Last Phase B+C 연동 및 실제 MORAI 검증

- 기준선: A/B `1575e77`, 독립 C 복원 `67ffdb0`
- 검증일: 2026-12-06
- 범위: C 추적 결과를 B의 **신규 정적 회피 대상 선정**에만 연결
- 비범위: Phase D~F, 동적 추월, A/PP/PID/Control/BehaviorManager 알고리즘 변경

## 인터페이스

C는 각 track에 원본 `/perception/lidar_frame`의
`source_object_keys`를 보존하고, 결과 묶음에 동일 source timestamp의
`source_obstacle_digest`와 `source_frame_seq`를 발행한다. B는 timestamp와
digest가 일치하는 C 결과와 원본 frame만 결합하고, 그 frame의 정확한
`footprint_indices`로 `STATIC` 원시 형상만 신규 회피 대상으로 만든다.
거리 근접 매칭은 사용하지 않는다.

`MOVING`, `UNKNOWN`, missed 또는 velocity-invalid track은 신규 B 대상이 아니다.
그러나 최신 원시 LiDAR 형상과 B 전용 high-body 형상은 분류와 무관하게 전부
충돌 검사에 남는다. 따라서 대상 선정과 충돌 공간이 분리된다. 이미 B가
활성화된 뒤에는 분류 변화나 C 누락으로 경로를 폐기하지 않고, 최신 원시
LiDAR와 차체·경계 검사로 기존 경로를 계속 검증한다.

기존 AB launch의 동적 분류 기본값은 `false`여서 B 단독 동작은 그대로다.
ABC launch에서만 이를 `true`로 넘긴다. A, Control, Pure Pursuit, PID 및
BehaviorManager node 소스는 수정하지 않았다.

## 직접 관련 검증

- C/B 정확 source-frame 결합, 0.2초 후방 동기화, 0.6초 신선도,
  MOVING/UNKNOWN 배제, 원시 충돌 공간 유지 및 기존 선택기: `40 passed`
- 격리 빌드: ABC 관련 10개 패키지 성공
- `/ctrl_cmd` 발행자: 모든 실제 시험에서 기존 `control_node` 1개
- rosbag: 생성하지 않음

독립 Phase C의 정차, 5/10/15 km/h, 정차→출발→정차, Ego 이동 중 정적
물체, 복수 ID 및 0.74초 가림 결과는
`docs/last_phase_c_restore_validation.md`에 기록했다.

## 실제 MORAI B+C 결과

### 정적 차량 단독

- 조건: `A219BS010301`, Ego 5 km/h, 정적 차량 station 70 m
- C: 동일 원시 source membership을 가진 `STATIC` track
- B: `STATIC_APPROACH → STATIC_SHIFT_OUT → STATIC_PASS → STATIC_RETURN`
- 인계: `phase_b_static → phase_a_normal`, 사유
  `STATIC_AVOIDANCE_COMPLETE`
- B 선택 1,025표본 실제 속도: 4.979~5.149 km/h
- B 선택 중 최대 브레이크: 0.0072, 0.5 km/h 미만 표본: 0
- 최대 절대 경로오차: 0.0214 m, 충돌: 0
- 시험 actor 제거, mission/parameter/Ego 위치 복원: 성공

정지·재출발 없이 회피, 통과, 원래 차선 복귀와 A 인계를 실제로 확인했다.
이 조건의 명목속도 자체가 5 km/h였으므로 20/60 km/h 재가속 증거로
과장하지 않는다.

### 이동 차량

- 조건: 같은 차선 10 km/h 선행 차량, Ego 5 km/h, 20초
- C: 137개 고유 source frame에서 `MOVING`; 기록 267표본 모두
  `source_object_keys` 포함
- B 선택: 0회
- Ego 주행 중 최대 절대 경로오차: 0.0087 m
- 충돌: 0, 임시 actor 제거 및 원상 복원: 성공

### 정적 차량 + 인접 차선 이동 차량

- 조건: 원래 차선 station 70 m 정적 차량, 인접
  `A219BS010302` station 30 m의 5 km/h 이동 차량
- `STATIC`과 `MOVING` 동시 관측: 374표본
- B는 정적 차량으로만 계획을 시작했고 MOVING을 신규 정적 대상으로 쓰지 않음
- 인접 차량이 실제 회피 경로를 점유하자 기존 원시 충돌 검사가
  `RETAINED_PATH_OCCUPIED`로 B 후보를 해제
- 기존 command watchdog에 의해 안전 정지, 충돌: 0
- 두 시험 actor 제거 및 원상 복원: 성공

이 시험은 인접 차선이 점유된 상태의 회피 성공 시험이 아니다. 이동 차량을
충돌 공간에서 삭제하지 않아 무리하게 진입하지 않았음을 확인한 안전 거부
시험이다. 정적 단독 조건의 연속 회피 성공과 구분한다.

## 남은 문제와 완료하지 않은 주장

1. 60→20 km/h에 필요한 기존 계산 거리 96~103 m보다 B 원거리 형상의 실제
   유효 범위 약 80 m가 짧다. C의 차량 track/STATIC 확정은 이보다 더 늦다.
   20 km/h 실제 시험에서는 C 분류 전에 A의 기존 경로 충돌 대응으로 정지했고
   B 진입은 없었다. 센서 범위·감속 능력 안에서 해결되지 않았으므로 60 km/h
   회피 성공으로 표시하지 않는다.
2. 위 이유로 B+C에서 20 km/h 회피 후 60 km/h 정상속도까지 실제 재가속한
   증거는 없다. 안전 기준이나 전체 기본속도를 낮추지 않았다.
3. `1575e77`의 장애물 없는 전체 경로 최대 오차 1.262 m(기존 A 단독 기록
   0.367 m 대비 증가)는 원인이 확정되지 않았다. 이번 변경은 A 경로·속도·
   PP·PID를 수정하지 않았고, ABC의 짧은 A 선택 주행 구간에서는 최대
   0.0087 m였지만 전체 2.44 km 재검증을 대신하지 않는다.
4. 일시 가림 중 C의 동일 ID 유지는 실제 시험으로 확인했다. 활성 B가 C 분류
   누락만으로 전환하지 않는 것은 소스와 직접 테스트로 확인했으나, 활성 B에
   인위적 센서 누락을 추가한 별도 MORAI 반복 시험은 수행하지 않았다.
