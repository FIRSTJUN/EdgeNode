최신 LiDAR TF 처리 보완·실센서 검증은 [pedestrian_lidar_tf_validation.md](pedestrian_lidar_tf_validation.md)를 참조한다. 아래 내용은 이전 시점의 조사 기록이다.

# MORAI K-City 보행자 진단 실환경 조사

2026-11-09 KST. **실제 센서 프레임을 받지 못해 보행자 인식·추적·TTC 정확도 검증은 미완료다.** 실제 확인한 것은 ROS graph/QoS, 진단 실행 경로, 센서 미수신 시 진단 출력이다. 아래 숫자는 센서 기반 인식 성능과 구분한다.

## 1. 실제 노드·실행 파일·실행 명령

- Python 구현: `edgenode_perception/pedestrian_node.py:PedestrianNode`.
- 노드명: `/pedestrian_shadow_node`.
- 패키지/실행 파일: `edgenode_perception pedestrian_shadow_node`.
- source `setup.py`에 entry point가 있지만, 기존 `/workspace/ros2_ws/install`만 source하면 실행 파일 목록에 없었다. 이전 `/tmp/edgenode-pedestrian-install`에는 있었다. 이번 수정은 별도의 `/tmp/edgenode-pedestrian-live-install`에 빌드했다.
- `edgenode_bringup/launch/autonomy.launch.py`에는 이 노드가 없다. 기존 launch를 수정하지 않았다. 이 launch는 Control도 실행하므로 이번 진단을 위해 실행하지 않았다.
- 관측 당시 기존 autonomy 컨테이너에는 Route Editor와 RViz가 실행 중이었다. Localization·Planning·Control·보행자 노드 프로세스는 확인되지 않았다. MORAI Simulator 프로세스는 존재했다.
- 실제 사용한 실행 명령은 아래 명령에 `timeout --signal=INT --kill-after=3 18`을 붙인 18초 제한 실행이다. 새 진단 노드만 실행·종료했으며 기존 운영 노드를 재시작하지 않았다.

컨테이너 `edgenode-autonomous-1` 안에서:

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-pedestrian-live-install/setup.bash
ROS_DOMAIN_ID=0 ros2 run edgenode_perception pedestrian_shadow_node --ros-args \
  --params-file /workspace/ros2_ws/src/edgenode_perception/config/pedestrian.yaml
```

기본값은 모델 미연결, LiDAR frame 검증 false, 카메라 교정 false, 제동 근거 없음이다. 이번 실행에서 이 플래그를 켜지 않았다. 새 노드는 `/perception/pedestrian_diagnostics`와 ROS 기본 parameter_events/rosout만 발행하며 제어·속도·경로 publisher는 없다.

## 2. LiDAR·카메라 연결 및 실제 기록

호스트와 두 컨테이너의 시간은 시간대 표시를 제외하고 일치했다. 양 컨테이너는 ROS_DOMAIN_ID=0, rmw_fastrtps_cpp, network=host, ipc=host였다. 이것만으로 센서 stamp의 clock domain이 검증된 것은 아니다.

| 입력 | 최종 graph publisher | QoS | 20초 / 10초 / 12초 관측 수신량 |
|---|---|---|---|
| `/lidar/points` PointCloud2 | MoraiSimNode | BEST_EFFORT, VOLATILE | 0 / 0 / 0 |
| `/camera/image/compressed` CompressedImage | MoraiSimNode | BEST_EFFORT, VOLATILE | 0 / 0 / 0 |
| `/camera/image/compressed/info` CameraInfo | MoraiSimNode | BEST_EFFORT, VOLATILE | 0 / 0 / 0 |
| `/object_status` ObjectStatusList | MoraiSimNode | RELIABLE, VOLATILE | 0 / 0 / 0 |
| `/ego_vehicle_status` EgoVehicleStatus | MoraiSimNode | RELIABLE, VOLATILE | 0 / 0 / 0 |
| `/localization/odometry` | 없음 | — | 0 / 0 / 0 |
| `/planning/local_path` | 없음 | — | 0 / 0 / 0 |
| `/planning/target_speed` | 없음 | — | 0 / 0 / 0 |
| `/tf` | MoraiSimNode | RELIABLE, VOLATILE | 0 / 0 / 0 |
| `/tf_static`, `/clock` | 없음 | — | 0 / 0 / 0 |

수집기는 센서 입력에 BEST_EFFORT/VOLATILE을 사용하며 위 publisher와 호환된다. 별도 8초 구독을 MORAI 컨테이너 안에서 수행했을 때도 LiDAR header가 오지 않았다. 컨테이너 간 전송 문제 하나만으로 원인을 확정하지 않는다. 초기 단발 CLI 조회에서 토픽이 없다고 나왔지만, 충분히 discovery한 수집기의 최종 graph에는 MORAI publisher가 확인됐다. **publisher 부재와 메시지 미수신은 별개의 결과다.**

10초 교차 관측에서는 `/route_editor/status` retained 메시지 1건을 정상 수신했다: `READY; WAITING_FOR_CURRENT_LINK; waypoints=0; start_link=none`. 따라서 수집기 전체가 메시지를 전혀 받을 수 없는 상태는 아니다. 마지막 12초 관측에서는 보행자 진단 70건도 정상 수신했다.

원본 기록(프로젝트 루트 기준):

- `local_data/pedestrian_validation/live_baseline/{summary.json,events.jsonl}`: 20.006초. 센서/정답/경로 0건.
- `local_data/pedestrian_validation/live_crosscheck/{summary.json,events.jsonl}`: 2026-11-09 22:39:17 KST부터 10.035초. Route Editor 상태 1건.
- `local_data/pedestrian_validation/live_shadow/{summary.json,events.jsonl}`: 임시 진단 노드와 동시 관측 12.012초. 진단 70건, Route Editor 상태 1건.
- `local_data/pedestrian_validation/analysis.json`: 위 실제 기록에서 계산한 요약.

이 JSONL은 메타데이터·진단값·객체 정보 수집 기록이며 raw rosbag이 아니다. 센서가 없어 이미지/점군 sample은 생성되지 않았다. 프로젝트 전체 검색에서 기존 `.db3`, `.mcap`, `metadata.yaml`은 발견하지 못했다.

## 3. 좌표계·시간 정합·모델 연결

이번에는 LiDAR 필드/프레임, 카메라 frame·내참수, extrinsic TF, sensor stamp 쌍을 받지 못했다. 이전 조사에서 한 번 받은 LiDAR `/map` 헤더는 역사적 관측이며 이번 세션에서 재검증하지 못했다. raw 점군이 실제 map 좌표인지 센서 좌표인지 헤더만 보고 정하지 않는다. frame_id만 `base_link`로 바꾸는 조치는 하지 않았다.

노드는 검증된 base_link 점군과 stamp 차이 0.1초 이내 odometry를 요구한다. raw LiDAR가 `/map`이면 기본 입력을 거부한다. 실측·동기화한 변환 어댑터가 필요하지만 근거 없이 추가하지 않았다. 카메라 intrinsic/extrinsic 검증 자료와 정상 projection overlap 증거도 없으므로 `calibration_verified=false`를 유지했다.

기본 YAML의 `camera_model_path`는 빈 문자열이다. 실제 진단 기록은 모든 프레임에서 `camera_model_connected=false`, `camera_model_error=CAMERA_MODEL_DISABLED`였다. 외부 Detection2D 입력을 구독하는 구현은 없고 CompressedImage→로컬 YOLO 가중치 방식이다. 저장소에 모델 파일이 있다는 사실은 연결 근거가 아니다. 임의 모델을 로드하거나 다운로드하지 않았다. 연결 시에는 `task=detect`, class 0의 이름이 `person`인 모델을 요구하도록 보완했다.

`sync.*.latest_stamp_delta_s`는 최신 수신 두 메시지의 stamp 차이이지, 실제 사용된 대응 쌍·물리적 동기화·calibration 증거가 아니다. 수집기 nearest stamp 통계도 교정 완료로 판정하지 않는다. 이번 값은 sample이 없어 null이다.

## 4. 정지 보행자·이동 보행자 추적 결과

| 검증 항목 | 실제 결과 |
|---|---|
| 정지 보행자 ID 유지·위치/속도 오차 | 평가 불가: 점군·이미지·정답 객체 0건 |
| 이동 보행자 ID 유지·횡단 속도·방향 | 평가 불가: 관측 사례 0건 |
| 거리·상대 속도 실측 일치 | 평가 불가: ego/track 입력 없음 |
| 카메라/LiDAR 실제 불일치 | 평가 불가: 두 센서 프레임 없음 |
| 실제 오검출·미검출률 | 계산 불가: 대응 가능한 정답/검출 sample 없음 |

위 결과를 보행자 0명, 오검출 0건, 미검출 0건 또는 정확도 100%로 해석하면 안 된다. 기본 `pedestrian_count=0`은 유효한 보행자 부재 증거가 아니다. `confirmed_fresh_pedestrian_count`, `measurement_valid`, `velocity_valid`, `risk_valid`를 함께 확인해야 한다.

카메라 미검출/모델 오류, 센서 시각 불일치, ambiguous projection, retained track의 상대 속도 표기 등은 합성 회귀 테스트로 검증했다. 실제 MORAI 사례와 구분한다.

## 5. TTC·충돌 위험과 센서 중단 대응

실제 받은 진단 70건은 약 10.000Hz였고 관측된 최대 수신 간격은 0.10031초였다. 70건 전부 다음 상태였다.

- `risk_evaluation_status=UNKNOWN`, `risk_valid=false`.
- `vehicle_stopped=null`: odometry가 없으므로 정차라고 단정하지 않는다.
- `stop_hold=true`, `speed_cap_mps=0`, `actuation_enabled=false`.
- 모든 필수 입력 `fresh=false`, track/hazard 없음, `WAITING_FOR_INPUT`.
- 카메라 모델 미연결, LiDAR/카메라 시간 차이는 null.

이 결과는 **센서 미수신 상태에서 진단 heartbeat와 shadow 정지 유지가 동작함**을 확인한다. 실제 차량이 정지했다거나 보행자를 보호하는 제어가 수행됐다는 뜻은 아니다. 입력이 오다가 끊기는 경우·오래된 stamp는 합성 회귀 테스트에서 확인했으며 실제 입력 중단 전후 전환 기록은 확보하지 못했다.

TTC 및 위험 정확성은 실측하지 못했다. 기존 알고리즘은 경로 투영 거리/ego 차속 및 6초 예측 창의 도착 시간 겹침에 대한 근사다. 상대 접근 속도의 정밀 TTC나 실제 충돌 확정 시간과 같지 않다. 특히 차속 0 근처의 최소 분모 0.1m/s, 예측 시간 격자 0.2초, 보행자의 급격한 방향 변화, 경로 끝/곡선 투영 모호성이 남아 있다. 실제 충돌 위험과 경로 점유 위험을 구분하는 추가 검증이 필요하다.

## 6. 수정 및 제어 연결 전 해결할 문제

이번 수정:

- `pedestrian_node.py`: JSON schema=2. 미수신/오래된 odometry에서 정차 여부 null, 위험 판단 UNKNOWN. 입력 수신 횟수·최신 stamp 차이·융합 거부 사유·모델 연결 상태·최근 유효 보행자 수 추가.
- 각 track에 마지막 관측 map 좌표, body 축의 상대 병진 속도, 방사상 접근 속도(양수=접근), 측정/속도 유효성 추가. 관측 위치 기반 값이며 오래된 track의 수치를 현재 실측으로 취급하지 않는다. relative_velocity는 회전하는 좌표계의 좌표 미분 전체를 의미하지 않는다.
- 로컬 모델 누락·클래스 불일치 시 프로세스가 죽지 않고 진단을 유지. 임시 SIGINT 종료에서 발견한 중복 shutdown 예외도 처리.
- `tools/perception/inspect_pedestrian_inputs.py`: 기간·출력 폴더 옵션, JSONL·요약, source stamp/수신 간격·주기·비단조 시각·최종 publisher/QoS, 객체 정답·TF 기록, 선택적 첫 이미지/점군 sample 저장. 정확도 미평가 상태를 명시.
- `test/test_pedestrian_node.py`, `tools/perception/test_inspect_pedestrian_inputs.py`: 위 동작 회귀 테스트 추가.

실제 제어 연결 전 해결할 순서:

1. MORAI에서 정차 상태로 LiDAR·카메라·객체 정보가 실제 갱신되는 원인/조건 확인. 이번 도구는 MORAI pause·센서 전송·Scene 설정을 변경하지 않았다. 중단의 내부 원인은 확정하지 않았다.
2. 검증된 Localization odometry와 로컬 경로 공급 확보. 기존 Autonomy를 실행하면 Control도 켜지므로 진단 목적으로 임의 실행하지 않는다.
3. LiDAR 원점/축/높이, 차량 자체 점군 상자·ground 모델, CameraInfo와 optical extrinsic, 실제 sensor clock 및 시간 정합 검증.
4. 검증된 person 모델 연결. 정지/이동/부분 가림/복수 보행자 장면과 `/object_status`의 단위·좌표를 맞춰 수동 라벨/정답 대조.
5. ID switch·누락 유지·거리/속도 오차, TTC 및 위험 오검출/미검출을 독립 기준과 비교. 정답 정보는 평가용이며 인식 입력으로 주입하지 않는다.
6. 추론·점군 callback이 동기 실행인 현재 구조의 처리 지연/멈춤을 독립 heartbeat와 worker 격리로 보완. 이번 10Hz 결과는 모델 미연결·점군 미수신 조건이며 부하 성능 검증이 아니다.
7. 실측 제동 능력·총 지연·정지 latch·기존 속도 제한 우선순위·Watchdog 경로 검증. 자동 회피에는 별도로 swept footprint/차선 영역/조향·곡률 연속성 검증 필요.

Pure Pursuit·PID·코너 감속·0.7 조향 제한·Watchdog·2m 경로 이탈 제한·신호등 비활성은 변경하지 않았다. 실제 감속·정지 연결, 회피 조향, 주행 활성화는 수행하지 않았다.

## 7. 사용자가 직접 확인할 명령

아래는 `docker exec -it edgenode-autonomous-1 bash`로 들어간 컨테이너에서 실행한다. 새 진단 노드를 실행할 때는 먼저 중복 여부를 확인한다. 기본 설정으로는 인식 정합성이 확보되지 않으므로 UNKNOWN/거부가 정상이다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-pedestrian-live-install/setup.bash
ros2 node list --no-daemon
ros2 pkg executables edgenode_perception
ros2 topic info /lidar/points -v
ros2 topic info /camera/image/compressed -v
# 주행 활성화 없이 메시지 갱신 여부만 확인
 timeout 10 ros2 topic echo /lidar/points sensor_msgs/msg/PointCloud2 \
  --qos-reliability best_effort --once --field header
 timeout 10 ros2 topic echo /camera/image/compressed sensor_msgs/msg/CompressedImage \
  --qos-reliability best_effort --once --field header
 timeout 10 ros2 topic echo /object_status morai_ros2_msgs/msg/ObjectStatusList \
  --qos-reliability best_effort --once --field num_of_pedestrian
```

진단 노드가 없을 때 첫 번째 터미널:

```bash
ROS_DOMAIN_ID=0 ros2 run edgenode_perception pedestrian_shadow_node --ros-args \
  --params-file /workspace/ros2_ws/src/edgenode_perception/config/pedestrian.yaml
```

두 번째 터미널에서 같은 환경을 source한 뒤:

```bash
ros2 topic echo /perception/pedestrian_diagnostics --field data
# 매번 새 폴더를 사용한다. sample 기록은 인식/교정을 위한 원본 관측이다.
python3 /workspace/tools/perception/inspect_pedestrian_inputs.py \
  --duration 30 --output /workspace/local_data/pedestrian_validation/user_stationary_01 --samples
# 이동 보행자 장면은 ego 주행 활성화 없이 MORAI에서 보행자만 움직이는 경우에 기록한다.
python3 /workspace/tools/perception/inspect_pedestrian_inputs.py \
  --duration 30 --output /workspace/local_data/pedestrian_validation/user_moving_01 --samples
```

기본 overlay는 컨테이너 `/tmp`에 있으므로 컨테이너가 교체되면 재빌드가 필요하다. 이 기록기는 rosbag을 대체하지 않는다. 상세 재생/시각화 검증에는 원본 센서·CameraInfo·TF·ego·path·객체 정답·진단을 rosbag으로 별도 기록해야 한다. 합성 센서/rosbag 재생은 운영과 분리한 ROS 도메인에서만 수행한다.

## 회귀/빌드 결과

최종 결과는 아래 추가 기록에 기재한다. 테스트는 `ROS_DOMAIN_ID=173`, `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`로 수행한다. 네 ROS 패키지 source 경로를 PYTHONPATH에 지정했다. 기본 pytest launch-testing 플러그인의 기존 hook 호환 문제를 회피한 조건이며 해당 플러그인 자체를 검증한 결과는 아니다.

- 최종 전체 회귀: **824 passed, 4 skipped, 511 subtests passed**, 13.99초. 기존 Matplotlib Axes3D 경고 1개.
- 보행자 및 수집기 관련 테스트: 기존 23개에서 **34개**로 증가.
- Perception 분리 빌드: **1 package finished**, 성공. build/install/log는 컨테이너 `/tmp/edgenode-pedestrian-live-*`이며 운영 install은 수정하지 않았다.
- `git diff --check`와 Python 문법 확인 통과.
- 최초 18초 임시 실행은 timeout의 SIGINT 후 기존 finally의 중복 shutdown 예외가 발생했다. 이를 `KeyboardInterrupt/ExternalShutdownException` 처리와 `try_shutdown()`으로 수정했다. 격리 domain=173에서 3초 제한 재실행은 traceback 없이 종료했다. timeout exit=124는 예정된 시간 제한 종료이며 초기화/센서 처리 오류가 아니다.
- 실제 주행과 정지/이동 보행자 성능을 검증한 결과는 아니다. 미수신 70개 진단만 실제 ROS 메시지 기록으로 확인했다.
