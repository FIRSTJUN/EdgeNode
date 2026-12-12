# Phase F 실행 프로필

`s4_f_mixed_traffic.launch.py`가 A~D 최적화 계획·승용차 추적 프로필을 그대로 포함한다. F에서만 NORMAL/급커브/동적 추월 목표를 60/30/30 km/h로 선택하고 인접 차선 후방 교통 증명 상한을 60 km/h로 올린다. 정적 B/E 회피 목표는 20 km/h로 유지한다. 30 km/h 동적 전환은 기존 1.5 m/s² 횡가속도 한도에 맞춰 더 긴 C2 전환을 생성하며, 지도·차체·곡률·조향 rollout·복귀 공간 검사를 모두 통과해야만 채택한다. 정차 버스 조건은 같은 Launch의 `tracking_profile_file`에 E의 `tracking_busstop_optimized.yaml`을 선택해 E에서 검증한 큰 차체 prior와 bounded fragment 연결을 그대로 사용한다.

30 km/h 동적 롤아웃은 2초 진행 거리, PP lookahead, 차체 전방 및 0.15 m 추적 여유를 합쳐 23.63 m를 요구한다. F는 검증 경로와 실제 Control 입력에 동일한 25 m 창을 사용한다. D/E 기본 20 m 창과 20/20/20 km/h, 동적 ENTRY 18 km/h, 후방 교통 30 km/h는 유지된다. F의 더 긴 후방 영역이 원시 센서로 증명되지 않으면 추월 진입하지 않는다.
