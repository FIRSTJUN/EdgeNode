# D80 완결 후속 입력 승격 — 개발·검증 중

D79 중간 체크포인트 `3e18bed`에서 계속한다. D는 미완료, E/F는 미착수다. D80은 기존 위치 보간0.25초·IMU50ms 정합·pair 대기0.25초·원본source0.5/0.6초·조향/차체/경계/복귀 안전 기준을 바꾸지 않는다. 고정 센서와 완료 v61/A/B/C 소스·설정도 유지한다.

D79 Low 실패의 원본 bag에서 cloud1795266505411000000은 IMU와 Odometry의0.294초 공백 사이에 있어 기존 보간 기준으로 사용할 수 없었다. 다음 cloud1795266505471000000은 원본 pose1795266505468000000/1795266505493000000(간격0.025초), 원본IMU1795266505468000000(시차0.003초)로 완결 가능했다. 필요한 실제 원본 메시지와 cloud reference는 HOLD 약0.267993초 전에 bag에 모두 수신됐다. 동시에 두epoch가 coordinator의inflight에 있었지만, timer는 앞의 사용 불가능한 cloud의 대기 만료만 기다렸다. `d80-original-successor-availability-in-d79-failure-r1.json`에 시각을 보존했다. 이는 입력 가용성 증명이며 수정 후의 실제 처리 성능을 대신하지 않는다.

D80은 이미 대기 중인 후속 cloud의 원본 입력이 완결되면 timer에서도 그 cloud를 즉시 처리한다. 기존 raw reference callback의 “더 최신의 완결 입력으로 사용 불가능한 대기 입력을 교체” 규칙을 timer에 동일하게 적용한다. 앞 cloud가 완결 가능하면 순서를 유지하며, 후속 cloud의 IMU나 pose가 없으면 승격하지 않는다. 원본 source를 수신 시각으로 바꾸거나 잘못된 frame을 정상 빈 도로로 발표하지 않는다. 원본 CDR과 사후 감사 자료는 따로 보존한다.

D79의 공통 모듈이 roof detector를 최상위에서 import하여 main 프로세스에도 D의 exact-radius backend를 로드하는 부작용도 발견했다. D80은 main/roof 실행 모듈을 분리했다. main은 기존 main backend, roof는 기존 D exact-radius backend를 사용한다. 각각 새 Python 프로세스에서 import한 함수 identity를 검사한다. D79 기록은 삭제하지 않으며 이 실행 차이 때문에 D79/D80 비교를 timer 한 항목의 순수 인과 비교로 표시하지 않는다.

원본 queued 입력·invalid pose·0.25초 보간 한도·역순 source 거부·후속 cloud의 완결 승격·미완결 승격 금지·완결 선행 cloud 순서 유지·프로세스별 backend 분리8개 검사를 통과했다. 2패키지 빌드도 통과했다. 선정 전체790검사(157.30초)가 통과했다. 실제 단일 스택11프로세스의getsockopt/NETLINK16MiB와 actuator ACK도 통과했다. 그러나 R1은 약6.3초에 원본IMU0.718초·GPS0.859초·Ego0.658초 공백으로 안전 HOLD하여 실패했다. 화면 캡처는 HOLD 약12초 전으로 해당 중단의 원인으로 단정하지 않는다. R2 전체90초는800source·최대0.420초·READY100%·새HOLD1로 실패했다. 같은 고정 스택의 R3에서는 별도 원본 수신기의 전체 CDR 해시·source/수신 시각과 처리 결과를 함께 비교한다. 압축 작업은 SIGSTOP하여 비교 중 부하를 분리한다. 실제 정지 기준 통과 전에는 주행하지 않는다.

고정 실행 소스는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d80_serialized_runtime_r1/edgenode_dynamic_overtake/`다. 지문은 `3229fbc21320523287ac15d751d492f672ba5cc02a874af34699b0553c9a024e`, manifest는 `d80-frozen-source-manifest-r1.json`이다. 명시적 선택은 D 전용 `perception_input_scheduling:=serialized_drain`; 기본 `independent`는 유지한다. 재현 시 기존 D79 명령의 PYTHONPATH만 D80 고정 경로로 선택하고, 실제 profile·지문·센서·소켓·actuator·원본 수신을 다시 확인한다. 실행 중인 스택에 중복 기동하지 않는다.

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 검사·빌드는 `d80-input-scheduling-regression-r1.*`, `d80-selected-regression-r1.*`, `d80-build-r1.log`; 기동·정지 검증은 `run-d80-8m-stationary-sequence-r1.py`, `d80-8m-r1-stationary-sequence.json`과 해당 단계의 원본 결과를 따른다. 성공 여부를 이전 버전의 결과로 대체하지 않는다.
