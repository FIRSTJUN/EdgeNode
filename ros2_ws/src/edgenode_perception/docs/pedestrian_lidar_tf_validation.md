후속 사람 검출·융합 구현 및 실제 검증: [person_camera_lidar_validation.md](person_camera_lidar_validation.md).

# LiDAR TF 처리 보완 및 실제 MORAI 검증

2026-11-09 KST. 수정본은 실제 `/lidar/points`를 메시지 시각의 TF로 변환하고 기존 클러스터·추적에 연결했다. **기존 운영 노드를 재시작/교체하지 않았으며 수정본은 별도 임시 노드에서만 검증했다.** 카메라 모델, 제어 연결, 주행 설정은 변경하지 않았다.

## 1. 정확한 원인

기존 `PedestrianNode.lidar()`는 TF를 전혀 구독/조회하지 않았다. 다음 조건을 모두 요구했다.

```python
lidar_frame_verified is True
msg.header.frame_id == lidar_base_frame  # 기본 base_link
```

따라서 `/map`을 `/lidar`로 바로잡아도 해당 입력은 `LIDAR_BASE_TRANSFORM_UNVERIFIED`로 거부됐다. 단순히 `lidar_frame_verified=true`만 주어도 `/lidar != base_link` 조건이 남으며, 두 프레임이 같다고 강제 설정하면 센서 장착 변환을 누락하므로 해결책이 아니다.

`input_counts.lidar`는 callback 첫 부분에서 증가한다. 반면 기존 `inputs['lidar']`와 `received['lidar']`는 변환·클러스터·추적까지 성공해야 저장된다. 실패 시 received도 제거했으므로 **수신 카운터가 증가해도 유효 입력 receive_age_s는 null**이었다. 이는 DDS 미수신이 아니라 처리 거부였다.

실제 TF에는 parent `/base_link`, child `/lidar`처럼 선행 `/`가 들어 있다. PointCloud 헤더만 정규화하면 부족하므로 수신 TF도 노드 내부 복사본에서 정규화해야 한다. 운영 `/tf` 메시지를 수정하거나 재발행하지 않았다.

## 2. 수정 파일 및 동작

- `edgenode_perception/pedestrian_node.py`: tf2 Buffer와 `/tf`, `/tf_static` 구독, 로컬 프레임 정규화, 정확한 stamp lookup, 지연 TF 재시도, 원시/유효 입력 카운터·실패 상세 추가.
- `edgenode_perception/lidar_transform.py`: 프레임명·변환 quaternion/translation·PointCloud 레이아웃/x/y/z 필드 검사와 vectorized rigid transform.
- `config/pedestrian.yaml`: `lidar_frame_verified`가 호환용 폐기 예정 파라미터이며 TF 검증을 우회하지 않는다는 설명. 값은 false 그대로다.
- `package.xml`: `tf2_ros`, `tf2_msgs` 실행 의존성 추가.
- `test/test_pedestrian_node.py`, `test/test_lidar_transform.py`: TF·시각·수신 카운터·변환 실패·원본 불변 테스트.
- `tools/perception/inspect_pedestrian_inputs.py`: 별도 검증 노드의 출력 토픽을 지정할 `--diagnostics-topic` 옵션.
- 이 문서 및 이전 두 보고서의 후속 보고서 링크.

카메라 모델 로딩/추론/설정과 `calibration_verified=false`는 변경하지 않았다. 정상 LiDAR라도 카메라가 미연결이면 보행자로 확정하지 않는다.

처리 순서는 다음과 같다.

1. 원시 수신 카운터와 원시 도착 시각 저장.
2. source/target 이름의 선행 `/`만 정규화. 빈 이름·공백·잘못된 내부 경로는 거부.
3. 유효한 양수 stamp와 신선도, PointCloud 길이/stride/XYZ scalar float 필드·offset·중복 이름 검사. 최대 120,000점 제한 유지.
4. `lookup_transform('base_link', 'lidar', Time.from_msg(msg.header.stamp))` 조회. source가 이미 base_link이면 명시적인 동일 좌표 변환이다. **Time(0), 최신 TF fallback, 장착 위치 상수는 사용하지 않는다.**
5. 변환 header/child와 유한 translation·정규 quaternion을 검증한 뒤 전체 XYZ에 `R*p+t` 적용. 비유한 점은 제외하되 유한점이 하나도 없으면 거부.
6. 기존 odometry 시간 차이 0.1초 제한과 pose 유효성 확인, 기존 클러스터링·map 추적 실행. map 추적은 기존 동기 odometry/yaw 방식을 유지한다.
7. 성공해야 `valid_input_counts.lidar`와 유효 입력 freshness 갱신. 지연 재시도로 처리해도 수신 시각은 최초 raw 도착 시각이며 완료 시각으로 데이터를 새것처럼 만들지 않는다.

MORAI의 장착 TF는 실제로 `/tf`에서 동적으로 반복 전송됐다. 점군 stamp보다 TF가 1–7ms 뒤에 처리되는 경우에는 한 개 최신 점군을 보류하고 TF callback 또는 timer에서 원래 stamp로 재시도한다. 새 점군이 오면 미해결 이전 점군은 폐기한다. stale/future stamp·잘못된 필드·변환 실패에는 shadow 안전 상태를 유지한다. 잠시 보류 중인 스냅샷에도 `LIDAR_REJECTED`, 원래 TF 오류, `lidar_pending=true`를 출력하므로 이는 즉시 누적 폐기를 의미하지 않는다. 실제 폐기는 `lidar_rejected_count`로 구분한다.

## 3. 실제 메시지와 좌표 변환 검증

기준 관측 12.009초에 LiDAR 110건, 카메라 360건, odometry 493건, 기존 보행자 진단 120건을 수신했다. 기존 진단의 LiDAR는 거부 상태였다.

PointCloud2 실측:

- header.frame_id=`/lidar`, 단조 증가 stamp.
- width=28800, height=1, point_step=16, row_step=460800, little endian.
- x/y/z/intensity는 각각 offset 0/4/8/12의 FLOAT32(count=1).
- 최종 성공 프레임에서 28,800개 유한점을 변환했다.

실제 `/tf`의 `base_link ← lidar` 변환:

```text
translation = [1.190000057220459, 0, 1.1100000143051147] m
rotation quaternion = [0, 0, 0, 1]
```

이는 사용자가 제공한 1.19m/0m/1.11m 및 identity와 부동소수점 오차 범위에서 일치한다. 이 수치는 비교 근거이며 코드에 오프셋으로 넣지 않았다.

실제 변환 예:

```text
sensor [1.799895048, 0, -0.433250666]
  base [2.989895105, 0,  0.676749349]

sensor [6.256442070, 0, -1.396937490]
  base [7.446442127, 0, -0.286937475]
```

성공 진단에는 requested sec/nanosec, 정규화 전후 프레임, tf stamp, 4×4 행렬과 변환 전후 샘플·범위를 기록했다. TF 기반 산술 잔차는 기록된 샘플에서 0m다. 이는 **TF를 올바르게 적용한 수치 검증**이며 실제 장착 위치 오차·차량 형상·보행자 위치·카메라 교정의 독립 실측 검증은 아니다.

회전 90도·역변환·다른 임의 TF translation을 사용하는 합성 테스트도 통과했다. 과거 `lidar_frame_verified=true`를 주더라도 TF가 없으면 거부하는 테스트를 추가했다.

## 4. freshness 및 fusion_status 변화

최종 수정본은 `/pedestrian_tf_validation`이라는 별도 이름, `/perception/pedestrian_tf_validation/diagnostics` 출력으로 20초 제한 실행했다. 수집기는 그중 15.000초를 기록했다.

| 항목 | 기존 동작 | 최종 수정본 기록 |
|---|---|---|
| 원시 카운터 | input_counts.lidar만 증가 | 마지막 스냅샷 137 |
| 처리 성공 카운터 | 없음 | valid_input_counts.lidar=136 |
| 누적 폐기 | 구분 없음 | lidar_rejected_count=1 |
| 보류 | 구분 없음 | 마지막 false |
| freshness.lidar.receive_age_s | null | 마지막 0.023109초 |
| freshness.lidar.source_age_s | null | 마지막 0.024678초 |
| freshness.lidar.fresh | false | 마지막 true |
| perception_error | LIDAR_BASE_TRANSFORM_UNVERIFIED | 성공 시 빈 문자열 |
| fusion_status | LIDAR_REJECTED | 성공 시 CAMERA_MODEL_DISABLED |
| camera_model_connected | false | false 유지 |
| actuation_enabled | false | 모든 기록 false |

15초 기록에는 별도 수집기 기준 LiDAR 137건과 진단 149건이 있다. 진단 131건은 LiDAR fresh/정상 처리, 18건은 정확한 stamp의 TF를 기다리는 `TF_EXTRAPOLATION` 스냅샷이었다. 첫 점군은 기동 시 TF 보류 후 다음 점군으로 교체됐고, 이후 마지막 카운터는 처리 136/수신 137이었다. 131/149는 **진단 스냅샷 비율**이며 점군 성공률이 아니다. 남은 TF 대기 구간을 숨기거나 검증 통과로 바꾸지 않았다.

정상 입력 구간의 `risk_evaluation_status=VALID`는 기존 기하 위험 계산의 입력 유효성 표시일 뿐 보행자 확정을 의미하지 않는다. 해당 구간도 모델 미연결·제동 미검증으로 `pedestrian_count=0`, `stop_hold=true`, `reason=BRAKING_UNVERIFIED`였으며 실제 차량 명령에는 연결되지 않았다. 기존 로직은 불확실 장애물에도 위험을 계산하므로 `risk=true`가 보행자 검출의 증거는 아니다.

TF ingest의 마지막 카운터는 accepted=3710, rejected=0이었다. 검증 중 운영 Localization/Planning/Control과 기존 pedestrian 프로세스는 PID 3220/3222/3224/3782로 유지됐다. 별도 임시 검증 노드는 예정된 timeout 종료 후 남아 있지 않았다.

## 5. 테스트·빌드와 기록

- Perception·Planning·Control·Localization 및 수집기 전체 회귀: **844 passed, 4 skipped, 511 subtests passed**, 14.32초. 기존 Matplotlib Axes3D 경고 1개.
- `ROS_DOMAIN_ID=173`, `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`에서 합성 ROS 테스트 실행. launch-testing의 기존 pytest hook 문제를 회피한 조건이다.
- Perception `colcon build`: 성공, 1 package finished. 운영 install 대신 아래 분리 디렉터리 사용.
- `git diff --check`, Python 문법 검사 통과.

```text
/tmp/edgenode-pedestrian-tf-build
/tmp/edgenode-pedestrian-tf-install
/tmp/edgenode-pedestrian-tf-log
```

실센서 원본 관측은 프로젝트 `local_data/pedestrian_validation/` 아래에 저장했다.

```text
lidar_tf_baseline/     # 12초, 기존 노드 거부 재현
lidar_tf_fixed/        # 첫 수정본 20초, TF 지연/9건 폐기 확인
lidar_tf_retry/        # TF 도착 즉시 재시도 포함 최종본 15초
lidar_tf_analysis.json # 세 기록의 카운터/상태/변환 수치 요약
```

각 폴더의 `summary.json`, `events.jsonl`, `first_lidar.npz`, `first_camera.png`를 함께 확인한다. raw 전체 rosbag은 아니며 NPZ는 첫 점군 bytes와 원래 header/field/layout metadata를 보존한다. 카메라 sample은 관측용이고 모델/융합 검증에는 사용하지 않았다.

## 6. 남은 검증과 운영 반영 상태

1. **현재 기존 `/pedestrian_shadow_node`는 이전 overlay를 계속 사용한다.** 요청한 무재시작 조건을 지켜 이를 교체하지 않았다. 코드와 새 빌드 검증 성공이 기존 프로세스의 자동 적용을 뜻하지 않는다. 다음 계획된 보행자 진단 노드 교체 때 새 overlay를 사용해야 한다. Localization/Planning/Control/MORAI 재시작은 필요 작업으로 제안하거나 수행하지 않았다.
2. TF 지연 시 잠깐 `fresh=false`/UNKNOWN이 되는 상태는 남는다. 더 긴 부하·packet loss·시뮬레이터 reset/stamp 점프·다중 점군 처리 지연 시험이 필요하다. 최신 TF fallback으로 감추지 않는다.
3. **ground/self filtering을 base_link 기준으로 재검증해야 한다.** ground_z_m=-1.3은 기존의 실험값을 유지했다. 실제 변환된 지면 유사 샘플 z≈-0.287m가 이를 통과하므로 지면이 장애물 클러스터에 합쳐질 수 있다. 이번에는 임의 ground 높이 튜닝이나 오프셋 조정을 하지 않았다. 변환 성공/25개 클러스터·27개 track 생성은 장애물 분리 정확성의 증거가 아니다.
4. map tracking은 기존 odometry/yaw와 0.1초 동기 기준을 유지한다. 차량 운동 시 정확한 stamp pose 보간·roll/pitch·장착 TF와 EKF map 원점의 정합은 별도 검증이 필요하다.
5. CameraInfo는 수신됐지만 stamp가 반복되는 현상이 있어 별도 조사 대상이다. 카메라 모델·camera optical extrinsic·보행자 확정·TTC/위험 정확도·정지/이동 보행자 추적 성능은 이번 작업의 검증 결과에 포함하지 않는다.
6. 실측 제동·지연·차선/주행 영역 및 회피 footprint 검증은 여전히 미완료다. 자동 감속·정지·회피 제어와 주행 활성화는 금지 상태를 유지했다. Pure Pursuit/PID/코너 감속/조향 제한 0.7/Watchdog/2m 경로 이탈 제한은 변경하지 않았다.

기존 노드를 건드리지 않고 같은 진단을 반복할 때는 컨테이너 안에서 새 overlay와 별도 이름·토픽을 사용한다. 동일 검증 노드가 없는지 먼저 확인한다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/edgenode-pedestrian-tf-install/setup.bash
ros2 node list --no-daemon
# 새 검증 노드만 제한 실행. 기본 카메라/융합/제어 비활성 유지.
timeout --signal=INT --kill-after=3 20 \
  ros2 run edgenode_perception pedestrian_shadow_node --ros-args \
  -r __node:=pedestrian_tf_validation \
  -p diagnostics_topic:=/perception/pedestrian_tf_validation/diagnostics
```

다른 터미널에서:

```bash
ros2 topic echo /perception/pedestrian_tf_validation/diagnostics --field data
# 매번 새 출력 폴더를 지정한다.
python3 /workspace/tools/perception/inspect_pedestrian_inputs.py --duration 15 \
  --diagnostics-topic /perception/pedestrian_tf_validation/diagnostics \
  --output /workspace/local_data/pedestrian_validation/lidar_tf_user_01 --samples
```
