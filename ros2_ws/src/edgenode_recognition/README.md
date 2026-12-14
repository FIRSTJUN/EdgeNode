# MORAI 카메라 인식과 Camera–LiDAR 진단

`integration/planning-camera-baseline`의 `autonomy_camera_baseline.launch.py`는 기존 속도 표지판 모델을 기본값으로 사용한다. V3는 `models/sign_cone_v3/best.pt`에 별도로 보존되어 있으며 `speed_sign_model_path`로 선택할 수 있다. V3 검증 기록과 당시 B140 표지판·신호등 카탈로그는 워크스페이스의 `local_data/sign_cone_v3_validation/`에 있다. 카탈로그는 해당 K-City 환경에 검토된 공식 표지판을 배치한 시험에만 적용한다.

ROS Humble에서 빌드한 오버레이를 활성화한 뒤 다음처럼 주행이 비활성화된 상태로 모든 인식 노드를 시작할 수 있다.

```bash
ros2 launch edgenode_bringup autonomy_camera_baseline.launch.py \
  speed_sign_enabled:=true \
  speed_sign_model_path:=/workspace/.integration-worktrees/planning-camera-baseline/models/sign_cone_v3/best.pt \
  speed_sign_catalog:=/workspace/local_data/sign_cone_v3_validation/reviewed_sdk_signs.json \
  signal_catalog:=/workspace/local_data/sign_cone_v3_validation/school_exit_catalog.json \
  object_fusion_enabled:=true \
  object_fusion_viewer:=true
```

GUI를 사용하려면 컨테이너에서 X11 디스플레이를 열 수 있어야 한다. 뷰어는 `ros2 run edgenode_recognition obstacle_live_viewer`로 따로 열 수도 있다. 융합 설정은 `config/obstacle_fusion.kcity.yaml`에 있으며 기존 로컬 COCO 가중치 `/workspace/yolo26n.pt`를 사용한다.

- `/perception/obstacle_fusion`은 클래스, 신뢰도, 카메라 상자, 매칭 상태와 소스 시각을 담은 JSON이다. 매칭된 객체의 `range_m`은 차량 기준 원점에서 LiDAR 클러스터 최근접점까지의 수평 거리다. `position_m`은 클러스터 경계의 중심이며 `base_link` 기준 X 전방, Y 좌측, Z 위쪽이다.
- `/perception/obstacle_fusion/debug/compressed`는 소스 카메라와 같은 타임스탬프의 주석 영상이다. 뷰어는 영상과 해당 객체의 거리·상대 좌표를 함께 표시한다.
- K-City Sonata의 640×480 카메라·LiDAR 장착 프리셋을 사용한다. `/lidar/points`에서 `/lidar` 원본 프레임만 사용하며 최대 소스 시각차는 75 ms다. 모호한 투영, 센서 미동기, 또는 LiDAR 근거가 없는 카메라 검출에는 거리와 좌표가 비어 있다.
- 노드는 카메라/LiDAR 입력과 두 진단 출력만 사용한다. Planning·Control에 전달하는 입력이나 동작 설정은 없다.

거리 융합, YOLO26n 추론과 뷰어는 [참고 브랜치의 구현](https://github.com/hanseong0402/ProgrammingProject/tree/0eeb6f2cc7d84a46a9cd8fb286cc128f55d68376)을 기반으로 한다.
