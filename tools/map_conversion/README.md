# NGII → EdgeNode Planning JSON

Python 3 표준 라이브러리만 사용한다. 패키지 설치와 ROS 실행이 필요 없다.
지원 입력은 WGS84 / UTM52N의 PointZ 노드와 단일 부분 PolyLineZ 링크다.
일반적인 MGeo 전체 스키마를 구현하는 도구가 아니라 현재 EdgeNode 로더에 맞춘 부분 스키마다.

```bash
python3 tools/map_conversion/convert_ngii.py \
  --input '/home/han/Downloads/SEC01_첨단주행시험로/HDMap_UTM52N_타원체고' \
  --output /home/han/EdgeNode/local_data/kcity_mgeo
```

출력 폴더가 없거나 비어 있을 때만 실행된다. 재검증은 별도 새 출력 경로를 지정한다.
원본은 읽기만 하며 JSON 3종과 `validation_report.json`을 생성한다.
직렬화 결과를 기존 DijkstraPlanner/MapMatcher로 로딩하고 합성 위치 매칭 및
두 링크 이상 경로 탐색을 확인한 뒤 출력한다. 원본 파일 SHA256은 global_info에 기록한다.
동시 변환 프로세스를 같은 출력 경로로 실행하지 않는다. 출력 중 I/O 실패 시 일부 파일이
남을 수 있으며 자동 삭제하거나 덮어쓰지 않는다. 재시도는 새 경로를 사용한다.

## 변환 규칙

- `ID` → `idx`, 노드 XYZ → `point`, 링크 XYZ 배열 → `points`.
- `FromNodeID` / `ToNodeID` → `from_node_idx` / `to_node_idx`.
- `Length` → `link_length`. 원본 DBF 필드는 `ngii`에 문자열로 보존한다.
- `L_LinkID` / `R_LinkID` → `left_lane_change_dst_link_idx` /
  `right_lane_change_dst_link_idx`. 이 정보만으로 차로 변경 허용 여부를 추론하지 않는다.
- `lazy_init`, `lane_ch_link_path`, 차로 변경 허용 플래그 및 합성 링크를 만들지 않는다.
  기존 Dijkstra는 lazy/차로 변경 경로가 있는 링크를 제외하지만, 이웃 메타데이터로
  새 edge를 만들지 않는다. MapMatcher는 이웃을 연속성 점수에 사용한다.
- `local_x = utm_x - 302459.942`, `local_y = utm_y - 4122635.537`.
  재투영·회전·형상 반전 없이 원본 Z를 보존한다. offset은 CLI로 지정할 수 있다.
- global_info의 origin은 변환 이력이다. 기존 Planning 로더는 이를 읽거나 다시 빼지 않는다.

## 검증과 제한

DBF/SHP/SHX 레코드 수·인덱스, PRJ, 중복/빈 ID, 노드·이웃 참조, 유한한 XYZ,
양의 Length 및 XY 형상 길이를 검사한다. 링크 첫/끝 XYZ와 From/To 노드가
기본 0.1m 이내인지 검사한다. 방향이 반대라도 자동으로 뒤집지 않는다.
이는 원본 위상과 형상 방향의 일치 검사이며 실제 교통 진행 방향의 현장 검증은 아니다.
진입/진출 링크가 없는 노드 수도 보고한다. 모든 노드 쌍의 도달 가능성을 보장하지 않는다.

원본 Length와 XY 형상 길이 차이가 `max(1m, 형상 길이의 5%)`보다 크면 경고한다.
원본 속성은 자동 보정하지 않으며 Dijkstra는 이 Length를 비용으로 사용한다.
현재 지도에서 해당 경고는 59개다. 예를 들어 A219BS010401은 원본 106.92m,
XY 형상 약 21.962m다. 따라서 결과가 형상 거리 기준 최단 경로와 다를 수 있다.
경로 비용 정책 변경은 원본 확인 후 별도 결정해야 한다.

## MORAI 실시간 정합성 검증 방법 (아직 수행하지 않음)

1. 차량을 정차시킨 상태에서 기존 MORAI/Localization을 사용한다. 이 도구는 차량 명령을 보내지 않는다.
2. `/gps`의 위경도와 east_offset/north_offset, Localization 입력/출력 시각과 frame을 기록한다.
   실제 토픽명은 실행 중 Localization 설정에서 확인한다. 유효한 양수 메시지 offset 쌍은
   기본 offset보다 우선하므로, JSON의 `local_origin_in_global`과 반드시 비교한다.
3. 같은 GPS를 WGS84 / UTM52N으로 투영한 값에서 실제 적용 offset을 뺀 XY가
   Localization 출력 XY와 일치하는지 확인한다. offset이 다르면 새 출력 경로로 다시 변환한다.
4. 직선·곡선·교차로의 여러 정지 위치에서 지도와 차량의 XY를 비교하고,
   ENU yaw(동쪽 0°, 반시계 양수)를 사용해 최근접 링크 거리·방향 차이·링크 ID를 기록한다.
   단일 위치의 매칭 성공만으로 지도 전체 정합성을 주장하지 않는다.
5. Planning 기본 허용 거리 4m/방향 차이 80° 이내 여부와 별도로 목표 정확도를 정해
   반복 오차와 일정한 편향을 검사한다. 시뮬레이터 차로 중심선과 지도 형상을 RViz에서 비교한다.
6. 타원체고 Z와 MORAI 차량/노면 Z는 별도로 비교한다. 일정한 수직 원점 차이 또는
   높이 기준 차이를 검증하기 전에는 3D 정합성을 주장하지 않는다.

현재 합성 지도 위치 테스트는 JSON/알고리즘 호환성만 확인한다.
실시간 정합성과 현재 MORAI 맵 버전 일치는 검증하지 않았다.

## 테스트

```bash
python3 -m unittest discover -s tools/map_conversion -p 'test_*.py' -v
docker compose exec -T autonomous bash -lc '
  source /opt/ros/humble/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  cd /workspace
  PYTHONPATH=/workspace/ros2_ws/src/edgenode_planning:$PYTHONPATH \
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
    ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 \
    python3 -m pytest ros2_ws/src/edgenode_planning/test -q -p no:cacheprovider
'
```

Planning 테스트의 ROS 통신은 별도 domain에서 수행하며 차량 주행 명령을 실행하지 않는다.
현재 컨테이너의 `launch_testing` 자동 플러그인은 설치된 pytest hookspec과 충돌하므로
위 명령에서만 외부 플러그인 자동 로딩을 끈다. 설치된 패키지는 변경하지 않는다.
Compose의 프로젝트 전체 bind mount로 호스트 `local_data/kcity_mgeo`는
컨테이너 `/workspace/local_data/kcity_mgeo`에 연결된다. Compose 변경은 필요 없다.

실행 결과: 변환기 unittest 7개 통과. 기존 Planning 테스트 308개 및 subtest 334개 통과.
컨테이너 내부에서도 생성된 JSON 4개와 origin을 확인했다.
