# OpenCV 2단계 — BEV 구현과 차선 관측 안정화

2026-11-10. 현재 `planning`에서 개발했다. 추가 브랜치·커밋·GitHub 푸시는 하지 않았다. 호스트 `/home/han/EdgeNode/ros2_ws`는 컨테이너 `/workspace/ros2_ws`와 같은 프로젝트다.

**코드 구현·합성 기하 검증·영상 회귀·빌드는 완료했다. 실제 MORAI의 미터 단위 BEV 검증은 미완료이며 `UNCALIBRATED`다.** 저장 설정을 실제 렌더러 교정값으로 승인하거나 임의의 CameraInfo/optical TF를 발행하지 않았다. 기존 로컬 패스와 미터 좌표 차이는 아직 계산하지 않는다.

## 1. 실제 카메라·TF 확인

수신 전용 5초 관측에서 영상 148개와 CameraInfo 148개를 받았다. 실제 영상은 640×480, header.frame_id는 `Camera-1`이다. CameraInfo는 width/height=0, K/R/P 모두 0, D 빈 배열, distortion_model 빈 문자열, stamp=0이었다. `/clock` 메시지는 없고 관측 노드의 use_sim_time=false였다.

| 항목 | 확인 결과 | 미터 변환 승인 여부 |
|---|---|---|
| fx, fy | 현재 CameraInfo로 얻을 수 없음. 실제 MORAI 저장 `focalLengthpixel=320`이지만 fx/fy 및 FOV 축·활성 렌더러 모델은 독립 검증되지 않음 | 미승인 |
| cx, cy | 저장 주점 (320,240)px, 현재 렌더러의 실측 교정 근거 없음 | 미승인 |
| 왜곡 계수 | 저장 `lensDistortion=[0,0,0]`; OpenCV D 모델과의 의미 대응이 미검증. 4/5계수로 임의 보충하지 않음 | 미승인 |
| base_link→Camera-1 | 영상 시각 TF의 위치 (1.850000024,0,0.980000019)m, quaternion xyzw=(0,0.074543624,0,0.997217754) | 장착 body TF 관측 |
| Roll/Pitch/Yaw | TF 기준 (0,8.550000915,0)°; 저장 설정 (0,8.55,0)°와 일치 | body TF이며 optical 변환 아님 |
| 카메라 높이 | base_link에 대한 z=0.98m. base_link와 노면 사이 관계가 독립 검증되지 않아 도로 기준 높이로 승인하지 않음 | 미승인 |
| optical frame | 관측 전체 TF 트리의 카메라 관련 프레임은 Camera-1뿐. camera_optical_frame / Camera-1_optical 조회 실패 | 미확인 |

읽은 MORAI 원본은 `/opt/morai/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/camera.json`이며 SHA-256은 `89076557163f6497f8d2f29e7986aa1dafc97934ae83ab55f1aedcb8ce20f294`다. 파일·센서 프로필·운영 노드·시뮬레이터는 바꾸지 않았다. body 카메라 TF를 optical TF로 직접 사용하는 실수를 차단했다.

## 2. BEV 모듈과 승인 조건

새 `lane_bev.py`는 왜곡을 포함한 raw 카메라 영상과 검증된 노면 평면 사이를 변환한다. `image_to_ground` / `ground_to_image`는 base_link의 XYZ와 유효 마스크를, `image_to_bev` / `bev_to_image`는 raster 좌표와 유효 마스크를 반환한다. `undistort_image`와 `rectified_to_bev_homography`도 제공한다. 실제 warp는 왜곡 보정과 노면 원근 변환을 한 번의 raw-image remap에 합성한다.

좌표 규약: optical=(오른쪽,아래,전방), base_link=(전방,왼쪽,위). `T_base_optical`은 optical 좌표를 base_link로 옮긴다. 도로 평면은 검증된 원점·전방 단위축·왼쪽 단위축으로 정의한다. BEV u는 오른쪽, v는 아래쪽이고 raster pixel center를 명시적으로 사용한다.

실제 운영 생성자는 검증된 REAL_CAMERA artifact만 허용한다. verified=true만으로는 부족하며 유효 K/D·모델·영상 크기·프레임, 회전/이동의 강체 조건, 노면 기준 높이/평면과 독립 지면 기준점 검증 자료를 확인한다. 최소 6개 지면 기준점의 비퇴화 배치·영상 범위와 재투영 최대 3px 이하도 검사한다. 이 수치 검사는 근거의 실제 독립 실측 여부를 대신하지 않는다. 현재 그러한 실측 자료가 없으므로 새 운영 artifact를 승인하지 않았다.

`lane_bev.calibration.example.json`은 verified=false, 알려지지 않은 K/D/optical TF/평면은 null이다. 실제 검증 없이 true로 바꾸거나 저장 focal 값을 채워 넣으면 안 된다. SYNTHETIC_TEST artifact는 운영 생성자·ROS 노드에서 거부하며, 단위 테스트가 명시적으로 허용한 인스턴스에서만 수치 검증한다.

거리 격자 설정은 전방 1–30m, 좌우 ±6m, native raster 0.05m/px를 기본으로 한다. 이는 보정 승인값이 아니라 검증된 변환이 있을 때 사용할 표시 범위 설정이다. 미보정 상태에서는 units=null, ground_boundaries_base_m={}, lane_width_m=null, center_error_m=null을 유지한다.

원본 영상 크기 변경은 artifact에서 uniform resize를 허용한 경우에만 K를 비례 조정한다. 비율이 바뀌거나 미승인 크기 변경이면 차단한다. 영상만으로 같은 종횡비의 crop/렌더러 변경을 증명할 수 없으므로 호출자는 resize-only라는 근거를 확보해야 한다. ROI 변경은 매 프레임 valid mask에 반영하고, 지평선 위·뒤쪽·영상 밖·설정 거리 밖은 무효로 처리한다. 유효 노면 ROI가 없으면 UNCALIBRATED/NO_VALID_GROUND_ROI다.

정상 보정에서의 `lane_width_m`은 공통 전방 위치에서의 **횡방향 경계 간격**이다. 곡선의 법선 방향 실제 차선폭 검증은 아니므로 lane_width_validated=false다. 차선의 도로/표식 의미도 road_boundary_verified=false로 남는다. 이 두 검증을 교정 수치 유효성과 혼동하지 않는다.

## 3. 차선 안정화

- 기존 CLAHE+Sobel·조명 보강·동적 ROI는 유지하고 `stabilization_enabled`로 새 동작을 선택한다. 기존 기본 KCITY의 새 기능 플래그는 false이며 YAML 개발 프로필에서 명시적으로 켠다.
- 정상 선폭의 변동, 지지 길이/연속성, 양측 대비, 페어의 선폭·곡률 관계, 급격한 회전과 큰 굴곡을 함께 검사한다. 짧은 노란색 표식은 대비·잔차·선폭 일관성이 좋을 때만 별도로 허용한다.
- 가장자리 후보의 한쪽 비도로 색상 맥락과 위치를 함께 기록한다. 매우 휘는 ridge, 짧고 불연속한 표식, 바깥 비도로 경계 의심 후보를 탈락시키고 이유·측정값을 보존한다. 이것은 학습된 연석 분류기나 도로 분할이 아니다.
- 시간적 연결은 페어 후보의 **순위**에만 사용한다. 현재 관측의 기하·도색 증거가 통과하면 과거 위치와 다르다는 이유만으로 페어를 제거하지 않는다. 초기 비교에서 기존 15번 프레임을 잃던 회귀는 이 원칙으로 해결했다.
- 관측된 경계의 현재 지지 범위를 이전 관측도 완전히 지지하고 RMS 변화가 영상 너비 2% 이하일 때만 제한된 시간 필터를 적용한다. 큰 움직임은 즉시 현재 위치로 출력한다. raw_polynomial_x_of_y_px/raw_points_px/raw_center_x_px를 별도로 기록한다.
- 현재 경계가 없으면 해당 필터 상태를 즉시 버린다. 과거 경계를 현재 관측으로 출력하지 않고, 재검출 첫 프레임에는 필터를 적용하지 않는다. 현재 지지 밖으로 이전 경계를 늘리지 않는다.

## 4. 기존 결과 보존과 동일 입력 회귀

1단계 소스는 local_data/lane_bev_stage2/stage1_snapshot에 복사했다. 기존 12장·361프레임의 1단계 결과 파일과 변경 금지 소스의 SHA-256 250개가 작업 전후 동일하다. lane_mask_legacy.py도 바이트 단위로 보존했다.

비교는 보존된 1단계(조명+ROI=true)와 2단계(조명+ROI+안정화=true)를 동일한 저장 영상에 실행했다. 원본 JPEG SHA-256을 프레임별로 남겼다. 기존 12장은 서로 다른 장면이므로 매 이미지에서 상태를 초기화하고 시간적 통계를 계산하지 않았다. 연속 361프레임은 한 장면의 약 12초 구간이다.

**정답 라벨이 없으므로 다음은 관측·시간 일관성 수치이며 정확도/위치 오차/precision/recall 개선이 아니다.**

| 데이터·버전 | 왼쪽 | 오른쪽 | 양쪽 | 신뢰도 중앙값 | pipeline 중앙값 ms | debug 포함 중앙값/p95 ms |
|---|---:|---:|---:|---:|---:|---:|
| 연속 361프레임 · 1단계 | 361 | 346 | 346 | 0.610 | 9.78 | 10.61 / 11.46 |
| 연속 361프레임 · 2단계 | 361 | 347 | 347 | 0.598 | 12.33 | 13.95 / 14.84 |
| 기존 12장 · 1단계 | 4 | 7 | 1 | 0.176 | 9.06 | 9.85 / 40.38 |
| 기존 12장 · 2단계 | 4 | 4 | 1 | 0.043 | 12.04 | 13.75 / 16.34 |

연속 영상에서 기존 성공 페어 손실은 0개, 새 관측은 1개다. 12장에서 기존 성공 페어 손실도 0개다. 1단계 이전 기준 알고리즘의 12장 페어 2개가 전부 복구됐다는 의미는 아니다. 단계별 기준을 섞지 않았다.

| 연속 관측 위치 변화(px) | 1단계 중앙값/p95 | 2단계 시간 필터 결과 중앙값/p95 |
|---|---:|---:|
| 왼쪽 | 0.036 / 0.111 | 0.010 / 0.038 |
| 오른쪽 | 0.098 / 1.041 | 0.087 / 0.957 |

이 변화 감소에는 시간 필터가 기여한다. 새 raw 검출의 변화가 그만큼 줄었다는 주장은 하지 않는다. 별도 raw/filtered JSON도 남겼다. 필터의 운동 지연·급커브·차량 이동 시 성능은 이 한 장면으로 승인할 수 없다.

12장의 오른쪽 관측 감소 인덱스는 [0, 1, 9]다. 0000의 노면 외곽을 따라 크게 휘던 후보, 0001의 급회전 ridge, 0009의 짧은 외곽 후보가 제거됐다. 0003에서도 원래 연석 후보가 제거되고 매우 낮은 신뢰도의 다른 경계가 남는다. 0005의 기존 성공 페어는 유지된다. 반면 0006의 도로 가장자리 후보와 노면 표식을 선택하는 사례가 남아 있다. 차선/연석 라벨이 없으므로 이 감소를 측정된 오검출 감소라고 부르지 않는다. 실제 차선까지 억제할 가능성을 포함해 별도 라벨 검증이 필요하다.

타이밍은 Python 3.10.12 / OpenCV 4.5.4 컨테이너의 같은 순차 replay에서 측정했다. pipeline 시간은 디버그 렌더링 전까지이고 debug 시간은 1단계 단일 영상/2단계 4분할 렌더링을 포함한다. JPEG 디코딩/인코딩·ROS는 제외한다. 12장 p95에는 초기화·고정 실행 순서 영향이 크며 BEV가 UNCALIBRATED이므로 실제 보정된 full raster warp 처리시간을 뜻하지 않는다.

## 5. 시각화·실시간·테스트·빌드

4분할 화면은 원본 카메라 / 전처리+cyan ROI / raw 관측+green 시간 필터·픽셀 폭·신뢰도 / BEV+유효 영역이다. 실제 보정이 없으면 BEV 칸에 UNCALIBRATED - NO METRIC GEOMETRY를 표시한다. 정상 BEV는 valid mask 윤곽을 표시하고 물리적 종횡비를 유지해 letterbox한다. native raster의 m/px와 화면 표시 resize를 구분한다.

실제 MORAI에서 10초 제한 진단을 실행했다. 기준 영상·개선 모자이크·BEV 토픽을 각각 218/218/218개 받았고 geometry 310개 중 310개가 FRESH였다. 모두 BEV=UNCALIBRATED, 모든 미터 결과 차단을 확인했다. heartbeat 메시지 수는 고유 영상 수가 아니다. callback 중앙값은 38.89ms이며 두 알고리즘·JPEG·3개 출력이 포함된다. 입력 약 30Hz의 모든 프레임 처리를 보장하지 않는다. 진단 노드는 정상 종료했고 node.log는 비어 있다.

기존 디버그 /perception/debug/lane_image/compressed는 모자이크를 제공하고, /perception/debug/lane_bev/compressed를 추가했다. 선택형 기존 알고리즘 /perception/debug/lane_baseline/compressed도 유지한다. live 도구의 baseline은 기존 원형 KCITY이며, 위 수치 비교의 baseline은 별도 보존된 1단계다. 영상 원본 header를 보존하고 stale 시 BEV/metric 상태도 무효화한다.

관련 pytest **70 passed**. 해석적 image↔ground↔BEV 왕복, 비영 왜곡, K 비례 스케일링·미승인 resize/프레임 거부, ROI 마스크 변경, 잘못된/미승인/합성 artifact의 운영 차단, 노드 header·stale 무효화, 원본 증거 보존, 작은 변동·큰 이동·20프레임 소실과 재검출, 기존 API 회귀를 포함한다.

알려진 합성 높이 1.5m / 좌우 ±1.5m의 3m 차선을 별도로 rasterize한 전체 파이프라인 테스트는 약 3.08m 횡방향 간격을 출력했고 ±0.15m fixture 허용 범위를 통과했다. 이는 합성 렌더링+검출 포함 단위 테스트이며 실제 MORAI 거리 정확도 증거가 아니다. 해석적 좌표 변환 자체는 알려진 점을 1e-5 수준의 테스트 허용 오차로 왕복 확인했다. 합성 화면은 SYNTHETIC TEST로 표시하고 운영에서 허용하지 않는다.

Perception colcon build 성공(1 package finished). 기존 install의 morai_ros2_msgs/edgenode_control/edgenode_planning을 의존성으로 사용하고 build/install/log는 local_data/lane_bev_stage2 아래로 분리했다. 기존 운영 설치 위치를 덮어쓰지 않았다. Planning·Control·Localization·APF 소스와 /ctrl_cmd 발행 구조는 변경하지 않았다. 차선 결과의 제어 연결·EDLines·차선 변경은 추가하지 않았다.

## 6. 수정 파일과 재현

- 신규 핵심 모듈: `edgenode_perception/lane_bev.py`, `lane_stabilization.py`, `lane_visualization.py`.
- 수정 핵심 모듈: `lane_pipeline.py`, `lane_tracker.py`, `lane_detection_node.py`. `lane_mask_legacy.py`, `lane_mask_color.py`, `lane_roi.py`는 1단계와 동일하다.
- 설정: `config/lane_detection.kcity.yaml`, `config/lane_bev.calibration.example.json`(신규). enabled=false 유지, 보정 artifact 경로는 빈 값이다.
- 신규 테스트: `test/test_lane_bev.py`, `test/test_lane_bev_node.py`, `test/test_lane_stabilization_stage2.py`.
- 도구: 신규 `tools/perception/probe_lane_calibration.py`, 수정 `evaluate_lane_stability.py`와 `validate_lane_live.py`.
- 본 보고서.

컨테이너에서 ROS setup과 기존 install/setup.bash를 source하고 PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:$PYTHONPATH를 설정한다. 평가 도구에 --baseline /workspace/local_data/lane_bev_stage2/stage1_snapshot --stage2 --manifest <기존 manifest> --output <새 경로>를 전달한다. 독립 사진에는 --independent-images를 추가한다. verified artifact를 시험할 때에도 --image-frame은 기록에서 확인한 프레임을 명시해야 하며, 기본값으로 Camera-1을 추측하지 않는다.

재현 결과와 원본 보존 위치:

- `local_data/lane_bev_stage2/acceptance_sequence/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}`
- `local_data/lane_bev_stage2/acceptance_scenes/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}`
- `local_data/lane_bev_stage2/scenes_v2/{review_0.jpg,review_1.jpg}`: 동일한 검출 동작의 육안 검토 모음.
- `local_data/lane_bev_stage2/live_calibration/evidence.json`, `morai_settings_evidence.json`
- `local_data/lane_bev_stage2/live_debug_v1/{summary.json,reports.jsonl,improved_*.jpg,bev_*.jpg,node.log}`
- `local_data/lane_bev_stage2/synthetic_geometry/{synthetic_only_bev.png,report.json}`
- `local_data/lane_bev_stage2/{tests.log,build.log,preservation_hashes.json,temporal_raw_vs_filtered.json}`
- 원래 1단계 결과: `local_data/lane_illumination_roi/acceptance_sequence`와 `acceptance_scenes` (변경 없음).

## 7. 실제 좌표 차이 계산 전 남은 조건

활성 renderer의 검증된 fx/fy/cx/cy·왜곡 모델, 이미지와 동기화된 유효 CameraInfo 또는 독립 검증 artifact, optical 축 및 T_base_optical, base_link 대비 실제 노면 평면/높이, 여러 거리·위치의 독립 2D–3D 기준점을 확보해야 실제 미터 BEV를 검증할 수 있다. 현재 이 조건은 미충족이다.

그 후에도 검출 경계의 도로 표식 의미와 곡선의 법선 방향 차선폭을 검증해야 한다. 로컬 패스와 비교하려면 영상 취득 시각의 base_link→패스 frame 변환, 패스 header/age, 동일 전방 위치 또는 법선 대응 규칙이 필요하다. 최신 TF를 임의 사용하거나 이미지 중앙 오차를 미터 오차로 바꾸지 않는다. 이번에는 경로/제어 입력을 구독·수정하지 않았다.
