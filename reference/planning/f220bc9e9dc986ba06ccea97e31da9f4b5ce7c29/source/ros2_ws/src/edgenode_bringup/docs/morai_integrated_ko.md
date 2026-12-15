# Ubuntu Host에서 MORAI 통합 자율주행 실행

## 1. Docker 개발환경 시작

Ubuntu 그래픽 세션에서 EdgeNode 저장소 루트(Compose 파일, `models/`, `local_data/`가 있는 위치)를 연다.

```bash
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
test -n "$DISPLAY" && test -r "$XAUTHORITY"
docker compose up -d autonomous
docker compose exec autonomous bash
```

컨테이너에서 ROS Humble과 이미 설치한 MORAI 메시지 overlay를 읽고, 통합 브랜치의 5개 패키지를 빌드한다. 아래는 검증에 사용한 작업 트리와 MORAI 메시지 overlay 경로다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/.integration-worktrees/planning-camera-baseline/ros2_ws
colcon --log-base log/camera_baseline build --symlink-install \
  --build-base build/camera_baseline --install-base install/camera_baseline \
  --packages-select edgenode_localization edgenode_control edgenode_planning edgenode_recognition edgenode_bringup
python3 -m pip install --target install/camera_baseline/edgenode_planning/lib/python3.10/site-packages pyshp==2.3.1
source install/camera_baseline/setup.bash
python3 -c 'import shapefile, shapely; assert shapely.__version__.startswith("2.")'
ros2 pkg prefix edgenode_bringup
ros2 pkg executables edgenode_recognition
```

## 2. MORAI 실행

MORAI Launcher에서 기존 K-City 지도와 Sonata를 로드한다. ROS 2 브리지는 컨테이너와 같은 `ROS_DOMAIN_ID`를 사용한다. 기존 시야각과 카메라 장착 위치에서 1280×960 압축 카메라를 `/camera/native/compressed`로 공급한다. LiDAR는 `/lidar/points`를 사용한다. Launch의 ROI 노드가 `/camera/image/compressed`를 640×480으로 한 번 발행하므로 MORAI에서 해당 레거시 토픽을 추가로 발행할 필요가 없다.

## 3. 통합 Launch와 편집 화면을 별도 터미널에서 실행

각 명령은 Ubuntu Host의 별도 터미널에서 한 번씩 실행한다. 통합 Launch는 Planning의 지도 매칭과 주행·인식 노드를 실행한다. Route Editor와 RViz는 독립 프로세스이며 예전 `rviz`, `route_editor_prefix`, `route_editor_click_topic` 인수는 제거했다.

### 통합 Launch

```bash
cd ~/EdgeNode
docker compose exec autonomous bash -lc '
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /workspace/.integration-worktrees/planning-camera-baseline/ros2_ws/install/camera_baseline/setup.bash
export ROS_DOMAIN_ID=0
exec ros2 launch edgenode_bringup morai_integrated.launch.py
'
```

기본 최대 속도는 60km/h이고 시작 시 `enable_drive=false`, `trial_timer_enabled=false`이다. 다음 두 명령은 기본 설치만 사용한다. 현재 Host의 기본 워크스페이스에는 통합 작업 트리의 `route_editor.py`와 `route_editor_node.py`를 반영했고, 전용 RViz 설정은 기본 워크스페이스의 실제 지도·차량·경로 토픽을 사용한다. 다른 Host에 배포할 때도 이 두 파일과 아래 RViz 설정을 함께 옮기고 `/workspace/ros2_ws`에서 `colcon build --symlink-install --packages-select edgenode_planning`으로 기본 설치를 준비한다.

### MGeo 및 Route Editor

```bash
cd ~/EdgeNode
docker compose exec autonomous bash -lc '
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
exec ros2 run edgenode_planning route_editor_node
'
```

### RViz

```bash
cd ~/EdgeNode
xhost +local:docker
docker compose exec \
  -e DISPLAY="$DISPLAY" \
  autonomous bash -lc '
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
exec rviz2 -d /workspace/ros2_ws/src/edgenode_planning/rviz/kcity_route_editor.rviz
'
```

이미 같은 도메인에 `/route_editor_node` 또는 `/rviz`가 있으면 해당 창을 재사용한다. 통합 Launch를 재시작할 때는 구동을 끄고 정차를 확인한 뒤 첫 번째 터미널만 Ctrl+C로 종료하고 다시 실행한다. 편집 초안은 독립 노드에 남지만 Planning의 활성 경로는 초기화된다. 차량 위치와 시작 링크를 확인하고 다시 활성화한다. 이후 ROS 명령은 1절에서 환경을 읽은 컨테이너 셸에서 실행한다. `export ROS_DOMAIN_ID=0`을 적용한다.

기본 카탈로그 `/workspace/local_data/morai_operator_left/signal_catalog.json`에는 B140 직진·보호구역과 B020 검토 연결로가 들어 있다. 다른 경로에 필요한 검토본은 `signal_catalog:=… speed_sign_catalog:=…`로 넘긴다. 지도 해시 검증 후 MGeo 일반도로와 B2 정지선, C1 신호등을 대조한다. 미검증 진행 방향은 검토된 진입 정지선에서, 지도 근거가 부족한 링크는 진입 전부터 정차 제한을 적용한다. `/planning/traffic_light_gate`의 `unreviewed_link`, `distance_to_stop_m`, `reason`으로 확인한다. 미검증 지점은 녹색만으로 통과할 수 없다. 무신호 전용 시험 모드는 이 Launch에서 항상 꺼져 있으며 신호 허가와 제동 여유가 확인되지 않은 구간에서는 기존 검증 상한과 정차 보호를 유지한다. ROI 01, 100m 시연 모드, 30의 0.70/1프레임 및 50의 0.80/3프레임 기준을 사용한다.

## 4. 경유지와 목적지 선택 및 활성화

차량을 정차시키고 `ros2 param get /planning_node enable_drive`에서 `False`를 확인한다. RViz의 **Publish Point**로 MGeo 경유지와 목적지를 순서대로 선택한다. 마지막 선택점이 목적지다. 기본 출발점은 차량의 현재 매칭 링크다. 필요할 때 RViz의 **2D Pose Estimate**로 편집기의 출발 위치와 방향을 고를 수 있다. 이 도구는 MORAI 차량을 재배치하지 않으므로 활성화 전에 실제 매칭 링크와 일치하는지 확인한다. **Preview Path**가 예상 차로, 방향과 정지선을 지나는지 확인한다. 잘못 선택한 점은 `/route_editor/undo`로 취소한다. 다음 명령으로 활성화한다.

```bash
# 마지막 점을 삭제하려면 ros2 service call /route_editor/undo std_srvs/srv/Trigger '{}'
# 초안을 비우려면 ros2 service call /route_editor/clear std_srvs/srv/Trigger '{}'
ros2 service call /route_editor/activate std_srvs/srv/Trigger '{}'
ros2 topic echo /planning/current_link --once
ros2 topic echo /planning/state --once
ros2 topic echo /planning/drive_status --once
ros2 topic echo /planning/traffic_light_gate --once
```

`success: true`와 `ROUTE_ACTIVATED`를 확인하고 활성 Global Path를 RViz에서 점검한다. 경로 활성화는 주행을 시작시키지 않는다. `GLOBAL_PATH_NOT_FOUND`가 나오면 구동을 끈 채 현재 링크와 `ros2 param get /planning_node route_start_link_id`를 비교한다. 차량을 이동한 직후에는 매칭이 안정될 때까지 기다리고, 링크가 다르면 초안을 `/route_editor/clear`로 지운 뒤 선택부터 다시 한다.

## 5. 주행 시작과 정지

경로가 `GLOBAL_PATH_READY`이고 실제 차로·방향과 일치하는지 확인한다. 검토된 신호 연결과 차체 여유가 확인된 경로에서 시작한다. 첫 확인은 정차 상태에서 짧은 주행 시간과 낮은 속도 상한을 설정한다. 통합 Launch의 기본 주행 허가는 적색 대기 중에도 유지된다. 시간 제한 시험은 시작할 때 `trial_timer_enabled:=true drive_duration_sec:=15.0`을 추가한다. 시험 시간은 대기를 포함하며 만료 후 false → true가 필요하다. 단독 baseline은 시간 제한을 기본으로 사용한다. 주행 전 `ros2 topic hz /perception/sign_cone/detections`와 `ros2 topic hz /recognition/traffic_light/detections`에서 입력을 확인한다.

```bash
ros2 param set /planning_node max_drive_speed_kmh 3.0
ros2 param get /planning_node trial_timer_enabled
ros2 param set /planning_node enable_drive true
ros2 topic echo /planning/target_speed --once
ros2 topic echo /planning/fsm_state --once
# 정지
ros2 param set /planning_node enable_drive false
ros2 param get /planning_node enable_drive
ros2 topic echo /ego_vehicle_status --once --field velocity
```

`/planning/target_speed`의 단위는 km/h다. 이 값은 곡선·목적지·신호·보호구역·표지판 제한을 반영한 최종 목표다. 실측 속도는 `/ego_vehicle_status`의 속도 벡터에서 확인하며 단위는 m/s다. 목적지 도착은 `GOAL_REACHED`, 목표 0, 실측 정차를 함께 확인한다.

## 6. 인식 결과 및 제어 경로

| 구분 | 노드 또는 출력 |
| --- | --- |
| 차량 경로 및 이동 상태 | GPS/IMU Localization, MGeo Map Matching, Planning의 Global/Local Path, Control |
| 지도 및 속도 판단 입력 | 신호등 YOLO/OpenCV 램프, 어린이 보호구역 YOLO/빨간 노면, ROI 01의 30/50 표지판 |
| 직접 구동 명령 | Control의 `/ctrl_cmd` |
| 경로 편집과 표시 | Route Editor와 RViz |
| 진단 | 사람·차량 YOLO26n Camera–LiDAR 융합, ROI 01의 `traffic_cone`, 선택적 융합 디버그 뷰어 |

```bash
ros2 topic echo /recognition/traffic_light/detections --once
ros2 topic echo /planning/traffic_light_gate --once
ros2 topic echo /planning/school_zone_gate --once
ros2 topic echo /planning/speed_sign_gate --once
ros2 topic echo /perception/sign_cone/detections --once
ros2 topic echo /perception/obstacle_fusion --once
```

융합 뷰어는 `object_fusion_viewer:=true`로 켠다. 사람·차량 및 라바콘의 진단 출력은 경로 회피, 추월, 안전거리 제어에 연결되지 않는다.

## 7. Planning·Control과 시험 감독기

| 구성 | 일반 통합 실행의 책임 |
| --- | --- |
| Planning | 경로와 구동 허용 상태를 검증하고 신호·속도 제한·목적지에 맞춰 목표 속도를 발행한다. 유효한 진입 허가나 경로를 잃으면 정차를 요청한다. |
| Control | Planning 목표와 Local Path를 조향·가속·제동으로 바꾼다. 입력이 없거나 만료되면 안전 제동한다. |
| Route Editor와 RViz | 경로를 편집·표시하고, 비활성 상태에서 검토한 경로를 Planning에 활성화한다. |
| 시험 감독기 | 별도로 실행하는 시험 프로그램이다. 시간 만료, 경계 여유 미확인, 지도 및 추종 조건 위반 등에 시험을 중단하고 구동을 끈다. 일반 통합 Launch에는 포함되지 않는다. |

한쪽 경계가 누락되면 차선 이탈 여부와 차체 전체 여유를 그 값만으로 판정할 수 없다. 반대로 유효한 경계 측정에서 여유가 부족하면 별도 안전 조건으로 처리한다. MGeo 중심선 및 Local Path 오차는 경로 추종 상태를 나타낸다. 차체 전체가 포장 영역에 남는지 확인하려면 독립적으로 검증된 도로 면이 필요하다. 두 좌회전 진출부는 이를 입증할 자료가 없어 완주가 승인되지 않았다. 감독기를 실행하지 않는 것만으로 해당 경로가 검증되지는 않는다.

## 8. 전체 시스템 종료

먼저 `enable_drive=false`, 목표 0 및 실측 정차를 확인한다. 일반 통합 실행에서 즉시 주행을 중단할 때는 위의 구동 비활성 명령을 사용한다. Control의 입력 감시 제동은 계속 활성화돼 있다. 통합 Launch 터미널에서 Ctrl+C로 노드를 종료하고 전체 종료 시에만 Route Editor와 RViz 터미널도 각각 Ctrl+C로 종료한다. MORAI에서 임시 시험 장면 객체를 제거하고 시뮬레이터를 종료한다. 해당 작업 전용 컨테이너였다면 Ubuntu Host에서 `docker compose stop autonomous`를 실행한다.

## 일반 주행 속도와 정지선

일반 통합 실행의 기본 최대 속도와 `reviewed_clear_speed_kmh`는 60km/h다. 검증된 지도에서 카메라 입력이 유효할 때 전방 정지선과 미검증 경계까지의 거리로 속도를 제한한다. 차체 앞부분과 정지선 사이 거리가 8m 이내인 좌회전 접근에서는 최대 4km/h를 적용한다. 일반 주행에서 해당 방향의 좌회전 허가가 확인되어 `GO_ON_GREEN`이 되면 이 제한을 해제한다. 이때도 안전 정지, 경로 곡률, 진출로와 다음 미검증 경계의 제동 제한은 유지한다. 허가된 좌회전 연결로의 급커브에서는 곡률에 따른 횡가속도 기준 1.25m/s²를 적용하고 조향 가능 범위를 벗어나면 기존 급커브 상한을 유지한다. 진출 후 다음 경계와 곡률, 표지판 및 보호구역 제한에 따라 속도를 회복한다. 시간 제한 시험에서는 일반 주행용 상향을 적용하지 않는다. 기존 경로 검증 상한을 사용하려면 `reviewed_clear_speed_kmh:=20.0`을 지정한다.

GPS 위치를 UTM으로 투영하고 해당 경위도의 자오선 수렴각을 IMU 방위각에 반영한다. 경로 진행 거리와 정지선은 원본 MGeo 경로로 계산한다. 조향용 Local Path는 원본 호 길이 기준 약 0.5m 간격으로 재표본화하며 평활화에 따른 각 표본의 이동은 최대 0.2m다. 마지막 2m에서는 원래 경로를 사용한다.

신호 허가 또는 제동 여유를 확인하지 못한 경우 기존 검증 상한을 유지한다. 기본 반응 시간 1초, 감속도 1.5m/s²에서 이 상한은 정지 목표 약 117m 전부터 내려가며 목표 35m 이내에서는 최대 20km/h다. 이는 앞부분 3.81m와 정지 여유 1.19m를 더하면 차량 기준점에서 정지선까지 40m다. 적색 정차와 미검증 경계의 정지 요구가 우선한다.

일반 주행에서는 진행 방향에 맞는 녹색 허가와 유효한 카메라 입력, 제동 여유를 모두 확인하면 거리 기반 상한을 적용할 수 있다. 통과 중에는 진입 당시의 신호 검증과 다음 정지 목표를 사용한다. 현재 속도를 v(m/s), 적용 거리를 d(m), 감속도를 a, 반응 시간에 추종 여유 0.7초를 더한 값을 t라 할 때 여유는 d − vt − v²/(2a)다. 여유가 양수이고 정차 가능 판정이 있을 때만 기존 상한보다 높은 제동 곡선을 허용한다. 곡률, 보호구역, 표지판, 목적지 제한은 별도로 적용한다. 이 계산은 시뮬레이션 계획 기준이며 제동 성능 보증이 아니다.

`/planning/traffic_light_gate`의 `speed_limits_kmh`에서 같은 주기의 항목별 상한을, `limiting_sources`에서 최종 결정 항목을 확인한다. `road_limit_mode`는 일반도로, 기존 검증 상한, 검증된 녹색 접근 및 교차로 통과를 구분한다. `brake_margin_m`는 상향을 검토하는 경우에만 계산한다. `school_state`가 `SCHOOL_ZONE_WAITING_FOR_RED`이면 보호구역 표지 검출 후 적색 노면 확인을 기다리며 30km/h를 적용한다.

경로가 실제 정지선 위에서 끝나면 `TERMINAL_STOP_LINE`으로 차체 앞부분과 여유 거리를 확보한다. 차량 기준점이 목적지 1m 이내에 도달하지 않으면 `goal_stop_latched`는 거짓으로 유지된다.

설치된 실행 안내는 `$(ros2 pkg prefix edgenode_bringup)/share/edgenode_bringup/docs/morai_integrated_ko.md`에서 확인할 수 있다.

## 시험 환경 확인

이번 MORAI 컨테이너에서 별도 저장한 센서 프로필은 `EdgeNodeROI.json`이다. 원래 설정에서 Camera-1 해상도와 출력 토픽만 바꿨다. FOV는 90°다. 센서 편집기에서 프로필을 로드하고 일시정지를 해제한 후 통합 실행을 확인한다.

```bash
ros2 topic info /camera/native/compressed
ros2 topic info /camera/image/compressed
ros2 topic info /ctrl_cmd
ros2 param get /planning_node traffic_light_associations_file
ros2 param get /planning_node trial_timer_enabled
ros2 param get /planning_node enable_drive
```

각 토픽 발행자는 하나씩이어야 한다. 기본 주행 전 마지막 두 값은 False다. ROS 노드가 표시돼도 카메라 입력이 없을 수 있으므로 영상과 인식 결과의 주기를 함께 확인한다.
