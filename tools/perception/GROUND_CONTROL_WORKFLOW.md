# 실제 지도–영상 기준점 수집 절차

이 도구는 기존 검출기·카메라 보정·차량 제어를 바꾸지 않는다. 지도 원본의 좌표와 원본 영상을 보존하고, 사람이 확인한 동일 물리적 지점의 대응만 기록한다. 생성한 후보가 실제 MORAI 노면 정답이라는 승인은 별개다.

## 1. 원본 지도 후보 목록

`ground_control_workflow.py catalogue --source <NGII 원본 폴더> --map-info <기존 global_info.json> --output <새 catalogue.json>`

B2_SURFACELINEMARK, B3_SURFACEMARK, C4_SPEEDBUMP의 원본 XYZ·multipart 경계·ID·속성·파일 해시를 보존한다. PolyLineZ/PolygonZ와 UTM52N을 검사한다. 원본 점의 중간 좌표, 지면 높이, 임의 경계점을 만들지 않는다. `layer/source_id/part_index/vertex_index`가 원본 꼭짓점의 고유 참조다.

원본 Z는 타원체고이며 MORAI 노면 Z로 사용할 수 없다. 기존 Planning XY offset은 검토 화면의 위치를 잡는 데만 쓴다. 검증된 `T_map_source`가 확보되기 전에는 source XYZ를 MORAI map/base 좌표로 내보내지 않는다. 선의 중간 digitization vertex가 물리적으로 식별 가능한 기준점인지는 사람이 판단해야 한다.

## 2. 원본 영상·동일 시각 TF·실제 패스 묶음

ROS 환경과 perception 소스 PYTHONPATH에서 다음을 실행한다.

`prepare_ground_reference.py --capture-dir <events.jsonl과 captures가 있는 폴더> --output <새 reference 폴더>`

기존 기록의 TF만 오프라인 Buffer에 적재한다. 두 변환(map←base_link, base_link←camera body)을 영상의 정수 ns 시각에 조회할 수 있는 최초 보존 영상을 선택한다. 실패한 첫 영상은 UNKNOWN으로 기록하고 다음 실제 보존 영상을 확인한다. latest TF로 대체하거나 TF를 ROS에 재생하지 않는다.

원본 이미지 bytes/hash, image stamp, 두 TF, 원본 events 해시와 source 파일을 bundle.json으로 보존한다. 실제 `/planning/local_path` 기록이 영상 시각 100ms 이내에 있으면 원본 payload와 시간 차이를 별도 저장한다. 헤더 시각과 기록 source 시각, map 프레임 및 2개 이상 pose를 확인한다. 이 조건은 입력 묶음의 근접성 검사이며 보정/정합 승인이 아니다. 기록이 없으면 새 경로를 만들지 않는다.

모든 출력은 **과거 기록**이다. 현재 실시간 입력으로 발행하거나 현재 local_path로 취급하지 않는다.

## 3. 사람이 물리적으로 같은 점을 확인

`review_ground_candidates.py --catalogue <catalogue.json> --bundle <reference/bundle.json> --output <새 review 폴더>`

원본 영상과 source map 후보를 나란히 그린다. 오른쪽 숫자는 원본 지도 점의 식별자이며 왼쪽 영상의 픽셀 대응을 뜻하지 않는다. candidates.json의 image_px/physical_meaning/uncertainty는 비워 둔다. 색칠된 지도 레이어나 Kind 코드만으로 의미를 확정하지 않는다. 방지턱 상단 등 공통 노면 평면 밖의 점은 평면 보정점으로 자동 채택하지 않는다.

운영자가 식별할 수 있는 같은 점을 찾았을 때만 다음 중 하나로 기록한다.

- `annotate_ground_point.py`: `--catalogue`, `--bundle`, `--labels`, `--landmark-id`, `--meaning`, `--reviewer`, `--pixel-sigma`, `--map-sigma`를 지정한다. 원본 크기의 별도 OpenCV 창에서 클릭하고 Enter로 저장한다. Esc/창 닫기는 취소한다. MORAI UI는 조작하지 않는다.
- `ground_control_workflow.py label`: 위 정보와 `--pixel <u> <v>`를 직접 제공한다. 좌표는 review sheet의 여백/축소 좌표가 아닌 **원본 이미지 픽셀**이다.

두 방법 모두 기본 reviewed=false다. 운영자가 동일한 물리적 노면 지점임을 확인한 경우에만 `--reviewed`를 명시한다. 가까운/중간/먼 거리와 좌우에 분포한 최소 6개가 필요하다. 같은 꼭짓점/물리적 위치를 여러 ID로 중복 집계하지 않는다. uncertainty는 측정·원본 정확도 자료에 따른 실제 값이며 도구가 기본값으로 채우지 않는다. GUI는 실제 운영자의 수동 입력용이며 자동으로 정답을 만드는 기능이 아니다.

## 4. 지도 등록과 수직 기준 확인

reference/registration.json은 초기 상태에서 T_map_source와 불확실성·evidence ID가 null이고 모든 검증 플래그가 false다. 실제 독립 측정으로 source UTM52N→MORAI map의 XYZ 등록을 확인한 자료가 필요하다.

등록 자료는 catalogue SHA, reference image SHA/stamp, source_crs=EPSG:32652, target_frame=map, rigid T_map_source, 등록 불확실성, evidence ID 및 수직 정합의 독립 근거를 포함해야 한다. 현재 카메라 후보에 맞도록 높이를 임의 조절하거나 같은 영상 보정으로 등록을 역산한 결과를 독립 근거로 쓰지 않는다. 플래그를 true로 바꾸는 행위만으로 물리적 검증을 대신할 수 없다.

## 5. 측정 자료 내보내기와 보정 잔차

`ground_control_workflow.py export --catalogue <catalogue.json> --bundle <bundle.json> --labels <correspondences.json> --registration <registration.json> --output <새 controls.json>`

등록·수직 기준·원본 버전·영상 시각·수동 검토·픽셀 범위·불확실성·공간 분포를 검사한다. 검증된 등록이 있을 때만 원본 source→map→동일 영상 시각 base 좌표를 계산한다. 부족하면 UNKNOWN과 missing 목록을 출력한다. 성공해도 calibration_verified=false를 유지하며 보정 검증에 사용할 측정 자료만 내보낸다.

`validate_ground_reference.py --controls <controls.json> --bundle <bundle.json> --calibration <독립 검토된 기존 GroundBEV artifact> --output <새 validation.json>`

기존 GroundBEV의 투영·역투영을 재사용한다. 유효 artifact와 대응점이 있을 때 기준점별 픽셀/노면 오차와 거리별 잔차를 계산한다. 실제 시각의 verified optical TF witness가 있으면 외부 파라미터와도 대조한다. 미승인 후보·부족한 기준점에는 수치를 만들지 않는다. 유효 운영 거리, 전체 변환 불확실성, lane width 오차는 별도 기준과 독립 측정 없이 승인하지 않는다. 실제 폭 정답은 같은 단면의 양쪽 차선 경계 측정이 추가로 필요하다.

이 도구는 local_path를 생성/수정/발행하지 않는다. 기존 정합 모듈의 실제 오프셋 검증은 카메라 보정과 해당 시각의 실제 패스가 모두 확보된 뒤 수행한다.
