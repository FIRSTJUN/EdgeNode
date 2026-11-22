# MORAI YOLO 신호등 인식과 Planning 연결

## 구현 범위와 검증 상태

인식 파이프라인과 기본 비활성 Planning 신호 게이트를 추가했다. 기존 perception_node는 보존했고
Autonomy launch에 새 노드를 자동 추가하지 않았다. 운영 노드·MORAI를 재시작하거나
주행을 활성화하지 않았다. Control/PID/PP/0.7/Watchdog/2m/코너감속/시간제한/경유지를 유지했다.

**실제 신호등의 색별 정확도와 정지선 대응/실제 제동·출발은 아직 검증되지 않았다.**
traffic_light_enabled=false,traffic_light_associations_file=""가 기본이다.
검증된 바인딩 없이 게이트만 켜도 ASSOCIATION_NOT_VERIFIED로 정지 요청을 내며 초록을 허용하지 않는다.
이 문서는 활성화 지침이 아니다. 실차용 검증된 기능으로 취급하지 않는다.

## 모델·실제 카메라

- /workspace/models/traffic_light_yolo/weights.pt,약5.2MiB,YOLO26n DetectionModel/task detect(2,504,970 parameters,학습메타데이터).
- 클래스0 green,1 red,2 yellow.좌/우화살표·보행신호 등의 클래스를 만들어내지 않는다.
- imgsz640,stride8/16/32.입력은OpenCV BGR uint8 HWC,Ultralytics가내부letterbox/정규화.
- 출력Results.boxes.xyxy는원본이미지픽셀,N×4. cls/conf는각N개.
- 모델SHA256:63340c6ba99bc324753584df28d4df2fc3ce5a551515de6f0d4909b6c651201c.
- 현재컨테이너Python:/opt/rf-inference/bin/python3,torch2.14.1+cu130,ultralytics8.4.55.
  이미설치된환경을사용했다.패키지나GPU드라이버를설치하지않았다.
  Ultralytics는ROS apt의존성으로추가하지않았으며이Python환경의외부의존성이다.
- 실제토픽/camera/image/compressed,sensor_msgs/msg/CompressedImage,JPEG640×480,
  frame_id Camera-1.Best-effort sensor QoS로수신한다.

실제한프레임추론CPU시간:첫회120.99ms,이후평균23.95ms(4회).
이는저장한한프레임의추론benchmark다.실시간스트림FPS나전체파이프라인지연의보장이아니다.
해당MORAI프레임에서는confidence0.4이상검출0개,UNKNOWN이었다.
적색처럼보이는등이있는장면이므로색별라벨링/누락검증이필요하며임의로threshold를낮추지않았다.
결과:local_data/drive_diagnostics/traffic_light_20261108/camera_smoke/.

## ROS 노드와 토픽

새console entry:edgenode_perception/traffic_light_node.

|방향|토픽|타입|내용|
|---|---|---|---|
|입력|/camera/image/compressed|CompressedImage|MORAI원본영상|
|출력|/perception/traffic_light_detections|std_msgs/String(JSON)|schema1,원본class/id/confidence/xyxy,source/receive/publish stamp,frame/image_size,state,status,처리지연/age/FPS/drop|
|출력|/perception/traffic_light/debug/compressed|CompressedImage|박스·클래스·confidence·시간표기JPEG,원본header유지|
|Planning출력|/planning/traffic_light_gate|std_msgs/String(JSON)|바인딩·상태·정지이유·속도상한·초록확인프레임|

perception의state는**영상전체증거요약**이며주행허가가아니다.
모든결과에route_association_verified=false를표기한다.최고confidence신호를현재경로신호로선택하지않는다.
UNKNOWN은모델클래스가아닌미확인상태다.원본class_name은변경하지않는다.
추론기본CPU/5Hz,검출confidence0.4. Planning은검증ROI안에서0.6미만증거를모호한UNKNOWN으로다룬다.

추론은단일worker,최신pending1프레임으로실행한다.독립10Hz timer가heartbeat를발행하므로
느린추론이UNKNOWN발행을막지않는다.원본source또는receive age0.5초초과,0/future stamp,
디코딩·모델·추론실패,검출없음은UNKNOWN이다.같은source프레임을재추론하지않는다.
완료된예전GREEN의timestamp를heartbeat시각으로덮어쓰지않는다.

## 지도 조사와 실제 바인딩의 미완료 사항

현재PlanningMGeo subset에는신호등·정지선ROS바인딩이없다.
원본NGII C1_TRAFFICLIGHT81개중기록된894m 경로link에연결된레코드는15개.
A219BS010649에는C119BS010003/C119BS010005/C119BS010006의3개가있다.
숫자type_code가서로다르므로차량/보행/회전신호의의미를추측해서합치지않았다.
B2표시에는일부link ID가있지만정지선종류·진입차로·카메라객체·차량전단과의대응은미검증이다.
원시후보는map_review.json에보존했으며자동으로정지선에nearest-match하지않았다.
MORAI /traffic_light_status도현재발견됐지만YOLO의대체허가/ground truth로자동변환하지않는다.

## Planning 정책(기본 비활성)

TrafficLightGate는별도검증artifact를필요로한다.설치되는example JSON은verified=false/빈목록이다.
필수field:

- root verified=true,route_sha256=route_digest(정확한전체XYZ경로),associations배열.
- 각항목signal_id,controlled_link_id,movement='straight',stop_arc_m(전체경로XY arc),
  front_offset_m(검증된차량기준점→전단),buffer_m,clearance_m,approach_m,max_heading_error_deg.
- camera_topic,camera_frame_id,image_size,roi_xyxy_norm=[x1,y1,x2,y2].

verified는외부검증artifact의표시일뿐,그문자만설정하면실제관련성이자동검증되는것이아니다.
이값들은실제정지선과카메라보정·차량footprint/지도검증후에만작성해야한다.
같은링크의여러등,반대차선·보행신호·화살표,영상상움직임에대해관련성을확인해야한다.
현재모델로좌/우회전허가를판별할수없어movement!='straight'는차단한다.

- 기능off또는enable_drive=false:기존동작유지,신호pass/green상태초기화.
- 경로hash/카메라/frame/해상도/ROI/방향/정지선유효성불일치:정지요청.
- 정지선 감속·초록 재출발 정책은 2026-11-08에 확장했다.
  최신 필수 검증 항목/수식/통과 후 처리/제동 한계는
  [정지선 제어 문서](../../edgenode_planning/docs/traffic_stopline_control.md)를 따른다.
- root stop_policy의 검증된 감속도·반응 시간과 각 항목의 stop_line_xy,
  stop_line_binding_verified/front_offset_verified/camera_binding_verified가 추가 필수다.
- 기존 verified 표시는 실제 지도·카메라·제동 검증을 대체하지 않는다.

## 빌드·실행(인식만)

Planning·Perception빌드후운영Planning/Control을재시작하지않았다.이전프로세스에새코드가
자동적용되지않는다.향후운영자계획재시작때도traffic_light_enabled=false와사용자3600초등override를보존한다.

이미traffic_light_node가실행중이면중복실행하지않는다.아래명령은인식증거만발행하며주행을켜지않는다:

```bash
docker compose exec autonomous bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
ros2 run edgenode_perception traffic_light_node --ros-args --params-file /workspace/ros2_ws/src/edgenode_perception/config/traffic_light.yaml
```

다른터미널에서:

```bash
ros2 topic echo /perception/traffic_light_detections
python3 -B /workspace/tools/perception/traffic_light_debug_view.py --output /workspace/local_data/drive_diagnostics/<새_영상_폴더> --duration 30
```

--show를추가하면기존X11/OpenCV GUI로볼수있다.여기서는GUI를실행하지않았다.
rqt_image_view는현재설치되어있지않으며추가설치하지않았다.뷰어는1초당JPEG1장을새폴더에저장한다.
모델원본한프레임재확인은traffic_light_smoke.py --output <새폴더>로가능하다.
디버그영상의색상은주행허가가아니다.항상JSON의source age/state와Planning게이트상태를함께본다.

## 남은 실제 검증

실제빨강/노랑/초록·무신호·역광·작은원거리등의정답라벨과오검출/누락률,
현재주행차로/신호방향·정지선대응,카메라외부보정/차량전단offset,거리별실제제동,
신호단절/변경때의안전정지,사용자감독의정지·출발을별도로검증해야한다.
이번에는실제차량에신호기반명령을보내지않았다.


## 빌드 폴더와 검증 기록

기존build/edgenode_perception/config에원본없는traffic_light_detector.yaml 링크가있어
첫일반빌드가실패했다.기존팀파일은삭제하지않고별도build_traffic_light로빌드했다.
새설치파일의링크대상이므로이빌드폴더는로그처럼삭제하지않는다.
기존설치의traffic_light_detector등옛실행파일은남겨뒀으며이번에사용하지않았다.

```bash
cd /workspace/ros2_ws
colcon build --build-base build_traffic_light --packages-select edgenode_perception edgenode_planning --symlink-install --executor sequential
```

설치위치는기존install이며Control/다른패키지의빌드파일을지우지않았다.
Planning의기존setuptools tests_require경고는있으나새빌드성공에영향없었다.
ROS2모의영상검증은domain193/LOCALHOST_ONLY에서실행했으며운영Control/MORAI와통신하지않았다.
검출·debug발행,무영상/느린추론시UNKNOWN,클래스/저신뢰충돌/ROI/카메라불일치,
정지선/초록확인/지도실패/시간만료/재배치/정지유지정책을검증했다.
실제카메라1프레임추론은읽기전용구독으로수행했고새주행은하지않았다.


## 이전 인식 단계 검증 결과 (정지선 확장 전)

전체Perception/Planning/Control/Localization/tools 회귀765 passed,521 subtests passed.
추론모델/영상오류의UNKNOWN과신호중단·빨강정지유지·재배치차단검증을포함한다.
독립build_traffic_light에서Perception/Planning 두패키지빌드성공.
운영Control max_front_steer_normalized는읽기조회로0.7유지를확인했다.

기존selected/images152장도새추론함수로CPU/640/confidence0.4검사했다.
모델검출박스수는green54/red123/yellow8.이는정답라벨기반정확도가아니라모델출력검사다.
기존양성red참조이미지에서confidence0.94433,green예제0.68463,yellow예제0.78189가나왔다.
예제에는차량등과보행자표시가함께있어색상클래스만으로대상차로신호를확정할수없다.
초기워밍업제외평균22.07ms.실제ROS스트림의처리율보장은아니다.
개별결과와debug예제는local_data/drive_diagnostics/traffic_light_20261108/dataset_output_check에저장했다.
정지선·카메라ROI·관련신호검증과실제신호별정확도/제동검증전까지자동연동은비활성으로유지한다.

변경파일은Perception의새logic/node/config/test/docs와setup/package의새실행항목/의존성,
Planning의traffic_light_gate/node/config/test/setup,tools/perception의smoke/viewer,
별도빌드산출물ignore규칙이다.기존모델가중치·데이터셋·RF-DETR·기존카메라노드는변경하지않았다.
