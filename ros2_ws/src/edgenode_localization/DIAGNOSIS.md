# Localization WAIT_FOR_SENSORS 진단 (2026-11-08 KST)

## 실제 운영 관측

- `/localization_node`는 1개였다. 기존 프로세스는 중지·재실행하지 않았다.
- 실행 중 소스와 build 설치본의 localization_node.py는 같았다.
- 기본 구독 QoS는 BEST_EFFORT / VOLATILE이며 MORAI와 호환됐다.
- `use_sim_time=false`, status 주기는 1초였다.
- 시스템 Python 읽기 전용 구독자의 10초 관측: GPS 0, IMU 0,
  GPS Odometry 0, EKF Odometry 0, status 10건 (`WAIT_FOR_SENSORS`).
- 후속 8초 관측: GPS·IMU·카메라·라이다·MORAI process status 모두 0건,
  Localization status 8건. 일시적인 UDP 전용 구독자도 같은 결과였다.
- MORAI 컨테이너 내부에서 별도로 구독한 IMU도 6초 동안 0건이었다.
- 양 컨테이너는 network=host, ipc=host였다.

따라서 현재 직접적인 원인은 Localization에 전달되는 센서 데이터가 없다는 것이다.
발행자/구독자 discovery 목록에 보인다는 사실은 메시지 전송의 증거가 아니다.
운영 노드에서 첫 GPS/IMU 수신 로그가 없다는 사용자 관측과도 일치한다.
다만 외부 관측만으로 운영 프로세스의 과거 콜백 실행 횟수를 직접 읽은 것은 아니다.
status 발행 중단은 재현되지 않았다. 타이머·executor는 동작하고 있다.

MORAI의 `/home/morai/.config/unity3d/MORAI/Simulator/Player.log`에는
`Native stacktrace:`와 Mono/UnityPlayer 네이티브 스택이 있었다 (224134행 이후).
로그 수정 시각은 2026-11-08 00:02:39 KST였다.
이는 시뮬레이터 측 이상을 의심할 근거지만, 충돌 유발 원인이나 현재 센서 중단과의
인과관계를 확정한 것은 아니다. MORAI 설정·프로세스는 변경하지 않았다.

## 초기화와 타임스탬프 조건

1. GPS 콜백이 유효한 경위도를 EPSG:32652로 변환하고 offset을 빼면
   `latest_gps_local`을 저장한다. GPS Odometry는 이때 발행된다.
2. IMU 콜백이 유한한 정규화 가능한 quaternion과 gyro를 받으면
   `latest_imu_yaw`를 저장한다. covariance 첫 값이 -1인 측정은 거절한다.
3. 두 값이 모두 있으면 도착 순서와 무관하게 EKF를 v=0으로 초기화한다.
4. EKF Odometry는 초기화 후 유효한 IMU 콜백에서 발행된다.
   IMU가 먼저 도착하고 GPS에서 초기화한 경우 다음 IMU에서 발행된다.
5. status는 센서와 무관한 타이머에서 발행된다. 유효 센서가 없으면 WAIT,
   초기화됐으면 READY다. 센서가 이후 끊기는 상황을 나타내는 stale 상태는 현재 없다.
6. 0 IMU stamp는 노드 시각을 사용한다. 중복/역행/긴 dt는 predict만 생략하며
   유효한 yaw 갱신과 Odometry 발행을 막지 않는다. GPS 속도 dt gate도 초기화를 막지 않는다.

## Python 실행 환경

설치된 console script의 shebang은 `#!/opt/rf-inference/bin/python`이었다.
`unset VIRTUAL_ENV`나 PATH 변경은 이 shebang을 바꾸지 않는다.
실제 프로세스도 이 가상환경 Python으로 실행 중이었다.
시스템 Python과 RF Python 모두 rclpy와 pyproj 3.3.0을 가져올 수 있었다.
Python 경로 차이만으로 센서 미수신의 원인이라고 판단하지 않는다.

기존 노드를 종료한 뒤 시스템 Python으로 실행하려면 다음 명령을 사용할 수 있다.
중복 실행하지 않는다. 이 명령 자체가 센서 발행 중단을 해결하지는 않는다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
/usr/bin/python3 -m edgenode_localization.localization_node
```

## 변경과 검증

운영 처리 코드와 설정은 변경하지 않았다. `test/test_sensor_transport.py`만 추가했다.
운영 센서·출력과 다른 UUID 토픽으로 remap하며 실제 DDS 메시지를 사용한다.
GPS→IMU / IMU→GPS 순서, 센서 전 WAIT status, 초기화, READY status,
GPS/EKF Odometry, 0/중복 IMU stamp를 확인한다. 실제 MORAI 정합성 테스트는 아니다.

```bash
docker compose exec -T autonomous bash -lc '
  source /opt/ros/humble/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  cd /workspace
  ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
    /usr/bin/python3 -m pytest ros2_ws/src/edgenode_localization/test -q -p no:cacheprovider
'
```

외부 launch_testing 플러그인과 pytest 충돌을 피하기 위해 해당 명령에서만
플러그인 자동 로딩을 끈다. 패키지·이미지·모델은 변경하지 않는다.
시스템 Python 결과는 19 passed (4.34초), 운영과 같은 RF Python 결과는
19 passed, 21 subtests passed (4.38초)였다.

## 남은 작업

MORAI의 실제 실행/센서 전송 상태를 확인하고 센서 발행을 복구해야 한다.
복구 작업은 이번에 수행하지 않았다. 복구 후 기존 Localization을 유지한 채
GPS/IMU 수신 → GPS Odometry → EKF_READY → EKF Odometry를 재관측한다.
운영 EKF 초기화/출력 성공은 아직 확인하지 못했다. 실제 좌표·방향·지도 정합성도 별도 검증한다.
