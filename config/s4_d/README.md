# D 전용 실험 프로필 — 아직 완료되지 않은 체크포인트

기존 v61/A/B/C 프로필과 기본 Launch를 덮어쓰지 않는다. D29의 첫20km/h 추월·복귀는 이전 센서 배치의 기록이다. 현재 사용자가 고정한 배치의 좌표 정합·관측 검증과 실제 재검증이 필요하다. 현재 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`이며 기존 D29 자료를 덮어쓰지 않는다.

`planning_20.yaml`은 NORMAL/SHARP/회피20km/h, `planning_15.yaml`은 각각15km/h다. 곡률·안전 추종·정적 전략은 이 목표보다 낮은 속도를 선택할 수 있다.15km/h에서는 지원하는 단일 native 쌍의 복귀 공간 부족에 대한 정상 추종을 별도 실제 시험했다. 센서 신선도0.6초·기존 차체·경계·도로·제동 검사는 유지한다. 현재 D 후방 입증의 교통 속도 가정은30km/h이며 F의60km/h 혼합 교통 검증을 대신하지 않는다.

정지·비활성 상태에서 기존 소유 스택/작업자 종료와 `/ctrl_cmd` 발행자0개를 확인하고 하나만 기동한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml
```

실제 설정·코드 지문·원시 센서 source 시각·주/보조 센서 READY·실제 정지·제어 발행자1개를 대조한 뒤 해당 시험만 수행한다. 실행 중 symlink 소스나 빌드 결과를 변경하지 않는다. 이 명령 자체를 D 완료·임의 도로의 성공 보장으로 해석하지 않는다.

현재 MORAI의 센서 위치·회전·종류·개수·토픽·주기·연결을 바꾸지 않는다. 불변 기준은 `user_fixed_sensors_20261120.json`, SHA256 `d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5`다. 후방 ID5/HDL64의 저장 정밀 좌표는x0.431,y0,z1.078m(사용자 표시x0.43,z1.08), 회전0, `/lidar_rear/points`, `d_roof_lidar`다. 원래4센서는 이전 기준과 정확히 같다. 기존2.20m·VLP16 후보·원래4센서만 있는 JSON은 역사적 보존 파일이며 현재 MORAI에 로드하지 않는다.

`rear_sensing.yaml`은 고정 스냅샷 경로·해시를 지정한다. 원시 광선 원점은 저장 정밀값을 사용하며 동일한 Ego 기준 차체 높이대0.21~0.71m를 후방 센서 기준−0.868~−0.368m로 변환한다. `perception_rear.yaml`의x원점0.431m·지면 문턱−0.968m·관측 상한0.332m는 기존 Ego 기준 높이를 보존한다. 센서 자체를 움직여 맞추지 않는다. 원시 프레임이 고정 계약과 다르면 정지한다.

다음 도구는 읽기 전용이다. 파일을 설치·복사·로드하지 않으며, 호스트의 현재 Sonata 저장 파일이 있으면 고정 해시와 대조한다.

```bash
python3 tools/s4_d_sensor_profile.py
```

과거 D29 재현에 사용한 센서 프로필 로드는 현재 고정 지시에서 허용하지 않는다. 새 고정 배치의 실제 좌표 정합과 후방 공간 관측을 입증하기 전에는 주행을 활성화하지 않는다. 이전 배치의 성공을 새 배치의 성공으로 합산하지 않는다.
