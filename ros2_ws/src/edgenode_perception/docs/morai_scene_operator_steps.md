# 실제 장면·기준점 준비: 사용자 조작 안내

이 문서는 사용자 화면 조작을 안내하며 Codex가 MORAI를 변경한 기록이 아니다. 기존 ego 차량은 정차·주행 비활성으로 유지하고, 운영 ROS2 노드·맵·센서를 재시작하지 않는다. 전체 Scenario Load/Reset을 실행하지 않고 보행자 편집만 수행한다.

## 장면 A — 정지 보행자

1. 현재 장면 보존이 필요하면 새 이름으로 Scenario 사본을 저장한다.
2. `Edit > Scenario > Scenario Edit Mode`에서 Pedestrian 목록과 Object Setting을 연다.
3. 현재 보행자가 2명이면 한 명만 카메라와 LiDAR 평가 영역에 남긴다. 다른 한 명은 평가 영역 밖으로 옮긴다. 기존 객체 ID 3(Man1), ID 2(Man5)는 관측값이며 UI에서 현재 ID를 확인한다.
4. ego 전방의 정지 보행자 위치를 설정하고 Walk Speed를 0으로 둔다. 자동 반복/보행이 시작되지 않는지 실제 위치 갱신으로 확인한다.
5. 객체 ID, UI 위치 x/y/z, heading/size, 좌표계와 단위, 위치가 mesh root인지 bbox 중심인지 기록한다. ego 기준점과 같은 map 원점인지도 확인한다.
6. 준비되면 `A 준비`와 위 기준 정보를 알려준다. 15~30초 기록에서 위치 변화·ID·거리 후보·정지 속도 drift를 확인한다.

## 장면 B — 이동·횡단 보행자

1. ego는 그대로 정지시킨다. 보행자 한 명만 전방 경로의 왼쪽에서 오른쪽 또는 반대로 움직이게 한다.
2. Motion Pedestrian/AI 모델에서 waypoint 두 개 이상을 만들고 경로가 실제 `/planning/local_path`를 가로지르게 한다. Walk Speed는 UI에 표시된 단위를 확인한다(예: m/s라면 1.0, km/h라면 같은 속도는 3.6). 임의로 단위를 추정하지 않는다.
3. Actor의 Activation Distance/waypoint 조건 때문에 멈춰 있으면 보행자 조건만 조정한다. ego를 움직여 활성화하지 않는다. UI 버전에서 항목이 다르면 동작 가능한 보행자 설정을 확인하고 실제 변위를 기록한다.
4. 보행자 ID, 시작/끝 위치, 속도 값과 표시 단위, waypoint 위치, 실제 이동 시작·종료 시각을 기록하고 `B 준비`라고 알려준다.
5. 정차 차량의 10m 이상 전방을 횡단하는 경우 경로 교차가 있어도 현재 차량 footprint와 충돌하는 유한 TTC는 없을 수 있다. 계획 목표 속도를 실제 ego 속도로 대신 넣어 TTC를 만들지 않는다.

## 장면 C — 보행자 없음

1. ego/카메라/조명을 유지하고 보행자들을 실제 영상 및 LiDAR 평가 영역 밖으로 옮긴다. 완전 부재 시나리오라면 보행자 객체가 없는지도 확인한다.
2. 모든 영상에서 사람 0명이라는 수동 라벨을 확인해야 한다. 모델이 0박스를 냈다는 이유만으로 부재 장면이라고 라벨링하지 않는다.
3. `C 준비`라고 알려준다. 마지막 보행자가 나간 뒤 tracker 유지 시간(2초)을 포함해 충분히 기록해 유령 track/오검출을 확인한다.

## 거리 기준 위치에 필요한 조건

ObjectStatusList의 `position`을 LiDAR 부분 cluster 중심과 곧바로 같은 점이라고 취급하지 않는다. 둘의 root/중심/표면 정의와 좌표계가 확인돼야 한다.

- 권장: MORAI에서 실제 정의를 확인할 수 있는 3D bbox 중심 또는 정적 표적의 명확한 공통 점.
- 기록 항목: 기준점 정의, 좌표와 단위, map/base_link 변환, 객체 ID, 시각, 측정 불확실성, 비교할 LiDAR 측정의 동일한 점 정의.
- 정적 평면으로 sensor range를 따로 검증하면 평면의 기준 거리와 LiDAR plane 거리끼리 비교한다. 이 결과를 보행자 부분 cluster centroid 정확도로 자동 승격하지 않는다.
- 기준이 없다면 `UNVERIFIED`를 유지한다. 이전 root/centroid 거리 차이 약 1cm는 공통 점에 대한 오차가 아니므로 정확도 근거가 아니다.

## 실제 영상 라벨

원본 image bytes/hash, source stamp, image size와 모든 보이는 사람의 박스를 같은 frame ID에 기록한다. 사람 없는 영상도 검토 후 빈 label을 기록한다. 검출 결과를 복사해 정답으로 만들지 않는다. 현재 제공한 12장 라벨은 고정 시점 두 사람 장면의 탐색용 부분집합이며 실제 이동/부재 라벨을 대신하지 않는다.

## 공식 UI 근거

[Scenario editor basics](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/scenario-editor-basics), [MORAI 26.R1 보행자 배치](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/-15). 기본 문서는 Scenario Edit Mode와 객체 속성 편집, AI 보행자의 waypoint 배치를 설명한다. 화면/모델별 세부 항목은 현재 설치본에서 확인한다.
