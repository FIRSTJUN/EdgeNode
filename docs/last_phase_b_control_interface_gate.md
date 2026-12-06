# Last Phase B 제어 인터페이스 및 MORAI 검증

## 기준과 변경 범위

- 기준 브랜치/커밋: `Last` / `5a37fe8`
- Phase A의 Pure Pursuit, PID, 게인, 기본 속도 프로파일, Global/Local Path
  생성 알고리즘은 변경하지 않았다.
- Control의 기존 입력 방식은 `behavior_plan_topic`이 빈 기본값일 때 그대로
  유지된다. 모듈형 A/B launch만 선택적 atomic `BehaviorPlan` 입력을 사용한다.
- Phase B는 독립 패키지 `edgenode_static_avoidance`에서 경로와 목표속도만
  생성한다. 차량 명령 발행자는 기존 Control 하나뿐이다.

## 승인된 최소 인터페이스

`BehaviorPlan` 한 메시지에 경로, 목표속도, target error, 제어 상태,
`common_stop`, 안전 인계 표식을 묶었다. Behavior Manager는 A 또는 B 중 하나의
완전한 메시지만 `/behavior/selected_plan`으로 내보내므로 서로 다른 ROS 토픽의
도착 순서가 planning cycle을 섞지 않는다.

B 선택 중에는 A의 원래 경로에 대한 장애물·경계 결과만 제어권에서 제외한다.
A의 센서 신선도, localization, `enable_drive`, 목적지 정지 및 공통 정지 권한은
계속 선택된 제어기에 전달된다. B는 선택된 회피 경로와 현재 차체의 도로 포함,
HD-map 경계 및 장애물 충돌을 계속 검사한다.

B 메시지가 stale/invalid가 됐다는 이유로 장애물이 남은 A 경로로 자동 복귀하지
않는다. 새 HOLD/복구 상태는 추가하지 않았으며, 출력이 끊기면 기존 Control의
0.6초 입력 watchdog이 정지 권한을 가진다. A 복귀는 다음을 모두 만족한 B의
명시적 인계 뒤 새 A 계획을 받아 수행한다.

- 원래 차선 중심 오차 0.35 m 이하
- 원래 차선 방향 오차 7도 이하
- 전방 20 m 원래 차선 차체 corridor의 도로·경계·장애물 안전

## Phase B 경로와 속도 계획

기존 Quintic Blend/Path Shifter 구조를 유지했다. 후보 생성에는 실제 ego 속도와
기존 `required_deceleration_distance`를 사용하며, 횡가속도 기반 전이거리,
생성 경로의 최대 곡률 및 기존 차량 조향 한계를 함께 검사한다. 선택된 경로는
새 센서 프레임마다 재생성하지 않고 보존하면서 남은 구간과 현재 차체를 갱신
검증한다.

서로 다른 DDS 토픽의 최신값끼리 단순 결합하지 않는다. pose history와 ego speed
history에서 LiDAR 정렬 시각 기준 ±0.2초를 만족하는 가장 최신의 완전한 source-time
쌍을 선택한다. 이 변경으로 정상 입력 순서 차이에서 발생하던
`INPUT_NOT_CURRENT`와 회피 중 계획 공백을 제거했다. 0.6초 freshness 계약은
그대로 유지한다.

## 직접 검증

직접 관련 테스트는 67개가 통과했고, A/B 선택기, atomic Control 입력, A의 공통
정지와 경로 전용 정지 분리, 경로 생성/감속/곡률/인계 및 비순차 DDS 입력을
포함한다. 6개 관련 ROS2 패키지는 격리 prefix
`/tmp/last_phase_ab_verify2_20261206`에서 빌드됐다.

최종 MORAI 정적 장애물 주행 결과:

- 상태 전이: `STATIC_APPROACH` → `STATIC_SHIFT_OUT` → `STATIC_PASS` →
  `STATIC_RETURN` → 새 A 계획으로 인계
- B 선택 시간: 17.663초
- 실제 속도: 주행 중 최소 0.551 km/h, 최대 19.887 km/h
- B 목표속도: 최소 13.977 km/h, 최대 26.347 km/h, 0 km/h 표본 없음
- 정지 후 재출발: 없음
- 최대 계획 공백: 0.112초
- 최대 경로 오차: 0.036 m, 최대 절대 조향 명령: 0.17
- 충돌: 0
- 이동 중 최고 브레이크 명령 0.8이 약 한 제어 구간 관측됐지만 실제 정지나
  반복적인 0 목표속도는 발생하지 않았다.
- 시험 actor 제거 후 `Ego`만 남았고, 스택은 `enable_drive=false`, 실제 속도
  약 0.000012 km/h, 브레이크 0.65, 제어 발행자 1, 충돌 0으로 안전 정지했다.

개발 중 서로 다른 정적 장애물 배치에서도 회피·복귀와 충돌 0을 확인했다. 최종
source-time pairing 수정 뒤 위 수치의 배치에서 다시 검증했다.

## 남은 검증 한계

현재 A301 배치에서 큰 차량의 유효 LiDAR 검출거리는 약 50 m였다. 기존 감속·횡
전이·안전 여유를 모두 적용한 60 → 20 km/h 후보에는 약 96~103 m가 필요하므로,
실제 60 km/h 도달 상태의 진입은 이번 배치에서 검증할 수 없었다. 이를 성공으로
보이기 위해 감속 또는 안전 기준을 낮추지 않았다. 기존 Phase A 원본의 장애물
없는 2,438.690 m 완주 결과는 별도 문서에 보존되어 있으며, 이번 작업에서는
불필요한 전체 경로 재주행이나 rosbag 기록을 하지 않았다.
