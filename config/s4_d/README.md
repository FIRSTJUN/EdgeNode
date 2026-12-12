# D/F 통합 실행 프로필

기존 A/B/C 기능과 안전 검사를 유지한다. D 단독은 `planning_20.yaml`, 완료된
F 통합은 `planning_optimized_af.yaml`을 사용한다. 현재 고정 센서 계약은
`user_fixed_sensors_20261120.json`이다.

두 정식 프로필의 NORMAL/SHARP 목표는 60/30km/h, 정적 회피는 20km/h다.
F는 추월 ENTRY/HOLD/RETURN을 30km/h로 사용한다. 특정 road-offset 증명,
재획득, 관측 가시거리 및 목적지 접근에 필요한 조건부 안전 감속은 유지한다.
조건이 해제되면 NORMAL 목표로 복귀한다.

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

현재 MORAI의 센서 위치·회전·종류·개수·토픽·주기·연결을 바꾸지 않는다.
불변 기준은 `user_fixed_sensors_20261120.json`이다. 후방 ID5/HDL64의 저장
정밀 좌표는 x0.431,y0,z1.078m, 회전0, `/lidar_rear/points`,
`d_roof_lidar`다. 이전 후보 센서 JSON과 중복 스냅샷은 제거했다.

`rear_sensing.yaml`은 고정 스냅샷 경로·해시를 지정한다. 원시 광선 원점은 저장 정밀값을 사용하며 동일한 Ego 기준 차체 높이대0.21~0.71m를 후방 센서 기준−0.868~−0.368m로 변환한다. `perception_rear.yaml`의x원점0.431m·지면 문턱−0.968m·관측 상한0.332m는 기존 Ego 기준 높이를 보존한다. 센서 자체를 움직여 맞추지 않는다. 원시 프레임이 고정 계약과 다르면 정지한다.

호스트 MORAI의 사용자 저장 `new_sonata.json`은 별도 보존 대상이며 이
저장소 정리 대상이 아니다. 고정 배치의 실제 좌표 정합과 후방 공간 관측을
확인하기 전에는 주행을 활성화하지 않는다.
