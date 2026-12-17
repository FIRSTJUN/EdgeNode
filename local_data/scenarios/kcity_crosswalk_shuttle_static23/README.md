# K-City 횡단보도 왕복 시나리오

현재 저장 구성에는 라바콘 5개, 제한속도 표지판 1개,
고정 K7 2대, 보행자 1명과 반복 주행 K7 1대가 포함된다. 공사차량과 목재 상자는 제외했다.

사용자가 배치한 `Man1` 보행자(actor `4`)를 현재 횡단보도에서 왕복시키고,
양쪽 끝에서 각각 10초간 대기한다. 이동 속도는 1.0 m/s이며 중지할 때까지 반복한다.

정적 차량 `fixed_demo_static_2`, `fixed_demo_static_k7_3`은 `scenario.json`의 좌표와
방향으로 고정된다. 속도와 최고속도 제한은 0이며 AI와 물리를 끄고 Pause 상태를
유지한다. 기존 actor가 좌표에서 벗어났거나 완전 고정에 실패하면 같은 ID와 모델로
재생성한 뒤 다시 고정하며, 적용 도구가 2초간 좌표 불변과 속도 0을 검증한다.
실행 중에도 1초 간격으로 두 차량의 위치와 속도만 조회한다. 5 cm 이상 이동하거나
실제 속도가 0.01 m/s를 넘은 차량만 저장 좌표로 복원하고 정지 설정을 다시 적용한다.
Ego는 제어하지 않는다.

반복 차량 `saved_overtake_k7_10kph`는 장애물 3 이후의 기본 경로 중심
`A219BS010314`에서 대기한다. `/planning/drive_status`가 `ACTIVE`이고
Ego가 시작점 79~109 m 전방 범위에 같은 방향으로 접근할 때
MORAI 네이티브 AI로 7.5 km/h 주행을 시작한다.
`A219BS010301`의 저장된 끝점까지 133 m를 이동한 뒤 정지한다. Ego가 끝점보다
100 m 이상 앞서고 시작점이 비어 있을 때만 한 번 시작점으로 복원한다. 이동 중에는
차량에 `SetTransform`을 사용하지 않는다.

## 적용 및 실행

MORAI를 다시 실행하고 K-City 장면 로딩이 끝난 뒤 다음 한 줄로 전체 객체를
복원하고 보행자 왕복을 시작한다.

```bash
bash /workspace/local_data/scenarios/kcity_crosswalk_shuttle_static23/start_saved_scenario.sh
```

반복 추월 차량만 제외하려면 동일 명령 앞에 다음 환경변수를 지정한다. 이 경우
시나리오가 소유한 반복 차량만 제거하며 정적 K7과 다른 객체는 유지한다.

```bash
KCITY_DISABLE_OVERTAKE_VEHICLE=1 bash /workspace/local_data/scenarios/kcity_crosswalk_shuttle_static23/start_saved_scenario.sh
```

동일한 동작을 단계별로 실행하려면 다음 명령을 사용한다.

```bash
cd /workspace
export PYTHONPATH=/tmp/edgenode_morai_grpc:/tmp
python3 local_data/scenarios/kcity_crosswalk_shuttle_static23/apply_scenario.py
python3 -u local_data/scenarios/kcity_crosswalk_shuttle_static23/run_scenario.py
```

실행 터미널에서 `Ctrl+C`를 누르면 보행자를 현재 위치에서 Pause 상태로 남기고
왕복 제어기만 종료한다. MORAI Simulator와 Launcher는 종료하지 않는다.

설정은 `scenario.json`, 마지막 배치 검증 결과는 `last_apply_receipt.json`에 저장된다.
