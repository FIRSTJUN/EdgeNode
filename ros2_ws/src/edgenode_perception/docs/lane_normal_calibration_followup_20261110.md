# MORAI 카메라 조사와 법선 폭 적용 수정

2026-11-10, planning 유지. 새 브랜치·커밋·푸시 없음. 기존 작업 트리 변경을 유지했다. Localization/Planning/Control/APF 및 차량 제어 연결은 변경하지 않았다. 해당 디렉터리와 APF 소스에서 작업 시작에 보존한 144개 파일의 SHA-256은 종료 시 모두 동일했다.

**기준선 법선의 위치별 폭을 잘못 적용하던 알고리즘을 수정했다. 실제 14프레임에는 반대 관측선과의 법선 교점 지지가 없어 생성을 계속 차단한다. 실제 카메라 보정·미터 정합·실제 가상선 정확도는 UNKNOWN이다. 임계값 0.15는 유지했다.**

## 1. 카메라·ROS2 센서 조사

현재 MORAI 저장 차량 프로필 `SensorInfo_2020_Hyundai_Sonata.json`을 읽기 전용으로 보존했다. 프로필 SHA-256은 `050e1aab2cf246b8ecfaca1864566b55305fa9def03753604c1d6dfeb010c856`이다. 경로는 MORAI 컨테이너의 `/opt/morai/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/` 아래다.

차량 프로필의 ROS2 native 센서 설정은 카메라 `/camera/image/compressed`, Camera-1, 약 30Hz; LiDAR `/lidar/points`, 약 10Hz; GPS `/gps`, 약 5Hz; IMU `/Imu`, 약 50Hz다. 저장 주기는 실제 수신 주기나 취득 동기화 승인을 뜻하지 않는다. 별도 camera.json의 저장 카메라 항목과 기존 조사도 참고했다. 시뮬레이터·센서 설정/transport/TF publisher를 수정하거나 재시작하지 않았다.

| 항목 | 확보한 근거 | 검증 범위/추가 측정 |
|---|---|---|
| 영상 크기 | 실제 150장 디코딩 결과 640×480 | 실제 크기 확인 |
| focal/principal | 저장 focalLengthpixel=320, principalPoint=(320,240) | active renderer의 fx/fy/cx/cy는 독립 검증 필요 |
| 수평·수직 FOV | 저장 cameraFOV=90, 축 불명 | 정사각 픽셀·핀홀·저장 focal 적용 시 HFOV=90°, VFOV=73.7398°라는 **설정 기반 추정** |
| 다른 FOV 해석 | 90°를 수직 FOV로 해석하면 fx=fy=240, HFOV=106.2602° | 축을 확인하기 전 가설로 분리. 어느 쪽도 승인 안 함 |
| 내부 파라미터 후보 | fx=fy=320, cx=320, cy=240 | 설정 기반 추정. 실제 K로 재발행 안 함 |
| 왜곡 | 저장 lensDistortion=[0,0,0], CameraInfo D 비어 있음 | 실제 왜곡 모델과 OpenCV 계수 대응 UNKNOWN. 영왜곡으로 승인 안 함 |
| 위치 | 저장/수신 body TF (1.85,0,.98)m | base_link 기준 위치 확인. .98m는 노면 기준 카메라 높이 측정값이 아님 |
| 자세 | body TF roll=0, pitch≈8.55°, yaw=0 | body 자세 확인, optical/renderer 규약 독립 검증 필요 |
| optical frame | camera_optical_frame/Camera-1_optical 없음 | 신규 TF 발행 안 함 |

설정 기반 optical 후보의 축은 body 기준 `x_opt=-y_body, y_opt=-z_body, z_opt=x_body`다. 이 축 변환과 body RPY를 합성한 `T_base_optical_candidate`를 저장했지만 `verified=false`, `metric_output_approved=false`를 유지한다. 노면 plane/높이를 가정해 운영 GroundBEV artifact를 만들지 않았다.

5초 읽기 전용 조사에서는 영상 150개, CameraInfo 149개, IMU 243개를 받았다. CameraInfo **149개 전부 K/해상도/stamp가 0**이었다. 기존 조사에서 native CCamera 발행 경로가 header frame_id만 채우는 것으로 확인된 근거는 `camera_calibration_stability_review.md`와 `local_data/pedestrian_validation/calibration_review/native_camera_info_evidence.txt`에 있다. 이번 작업에서 MORAI 바이너리를 변경하지 않았다.

### 시각 조사

- 영상 stamp에서 map←base_link TF 조회: **150/150 성공**. latest TF로 대체하지 않았다.
- 영상 수신 ROS 시각−영상 stamp: 중앙값 **3.400ms**, p95 **5.856ms**, 최대 **7.673ms**. 디코딩 및 callback 스케줄링을 포함한 관측 지연이며 취득 시각 오차가 아니다.
- 가장 가까운 IMU header stamp와 영상 stamp의 절대 차이: 중앙값 **3ms**, p95 **16ms**, 최대 **18ms**. 최근접 timestamp 차이는 센서 취득 동기화의 정확도 증명이 아니다.
- `/clock` 0개, 조사 노드 use_sim_time=false.
- `/localization/odometry`, `/planning/local_path` 수신 0개. 별도 graph 조회에서도 두 publisher는 **0개**였다. TF 조회 가능성과 현재 Localization/Planning 출력 존재를 구분해야 한다.
- CameraInfo 시각은 0이라 영상과의 대응을 확인할 수 없다. optical TF도 없으므로 완전한 optical/base/map 시간 정합은 미검증이다.

원시 정수 ns 영상·IMU·TF 조회 시각은 `local_data/lane_normal_fix/live_calibration/timing_samples.json`, 요약은 `evidence.json`에 있다.

### 독립 노면 기준점 검증

가용 기록에는 동일한 물리적 노면 지점을 나타내는 독립 측정 3D 좌표와 2D 픽셀 대응이 확보되어 있지 않다. 기존 사람/LiDAR 후보 투영은 노면의 독립 제어점 라벨을 대신할 수 없다. 실제 재투영/미터 거리 오차를 산출하거나 보정을 승인하지 않았다.

새 `tools/perception/estimate_morai_camera.py`는 저장 설정의 가설과 선택적 독립 기준점 잔차를 계산한다. 기준점 입력은 `independent_measurement=true`, evidence_id, 6개 이상의 ground_control_base_m/image_control_px, 독립 측정 plane_origin_base_m/단위 plane_normal_base가 필요하다. 점들의 비공선성·영상 분포·노면 일치를 검사한다. 각 FOV 가설의 재투영 px 오차와 노면 역투영 m 오차를 기록한다. 왜곡이 미확보라 해당 평가에는 ZERO_OPENCV_DISTORTION_UNVERIFIED라는 추가 가설을 명시한다. 잔차가 작아도 자동 승인하지 않으며, 별도 검증 artifact 작성·검토 전까지 후보는 미승인이다. 테스트의 기준점은 SYNTHETIC_ONLY이며 실제 측정으로 집계하지 않았다.

## 2. 실제 14프레임의 오류 원인

원본 SHA를 확인한 동일 361장 관측을 보존된 수정 전 builder와 수정 후 builder에 독립 상태로 입력했다. 이 기하 비교의 시각은 지정한 30Hz replay 시각이며 실제 취득 시각으로 해석하지 않는다. 별도로 전체 영상 파이프라인도 동일 옵션으로 전후 실행했다.

기존 .906의 의미를 바로잡는다. 이 값은 반대 관측선의 지지 구간을 벗어난 가상 점에서 유한 관측 선분까지의 거리를 폭으로 나눈 값이다. 실제 노면 가상선 위치 오차나 지지가 있는 교점에서의 재현 오차로 사용할 수 없다.

| 검사 항목 | 확인 결과 |
|---|---|
| 픽셀/BEV 좌표 혼용 | 없음. 14개 전부 UNCALIBRATED/PIXELS_RELATIVE, `(s,t)=(-image_y,-image_x)`라는 거리 보존 픽셀 좌표 사용 |
| 법선 길이 | 단위 길이, 부동소수 오차 수준. 접선과 수직 |
| 법선 부호 | left→right는 t 감소(영상 x 증가). 부호 오류 없음 |
| 원근 폭 변화 | 폭 source index 13 예: 중심 법선 폭 83.59–240.84 상대 px. 이미지에서 폭 변화가 큼 |
| 측정·적용 위치 | **중심선의 q에서 측정한 법선 폭을 기준선의 같은 forward q에 적용**. 측정 중심과 기준선의 위치·접선이 다르므로 같은 물리적 절단면의 폭이 아님 |
| 비교 위치 | 14개 전부 이전 가상 샘플 중 반대 관측선의 forward 지지 안에 들어오는 점 0개 |
| 실제 법선 교점 | 각 source 관측 페어의 기준선 법선과 반대쪽 유한 관측 선분의 양의 교점 0개 |
| 폭 이력 나이 | 1–3 처리 프레임. 이력 자체는 유효했지만 기준선 법선 생성에 필요한 교점 지지가 없었음 |
| 곡선 | 중심선/기준선 접선과 station 차이가 곡선에서도 발생함. 알려진 법선 생성 곡선으로 별도 검증 |

source index 13에서는 왼쪽 기준선 기울기 중앙값 약 -1.404이고, 기존 오프셋의 forward 이동 중앙값은 -130.17px였다(영상 y는 약 +130.17px). 이 점들이 반대쪽 관측 범위 밖으로 이동했다. 부호를 뒤집거나 법선을 재정규화해 해결할 문제가 아니다.

14개 모두 기존 raw ratio 중앙값은 **0.9061106662**, 비교 지지 0개, 기준선 법선의 관측 교점 0개다. 상세 표는 `local_data/lane_normal_fix/real_comparison/blocked_frames.md`, 원본 수치는 `blocked_frames.json`에 있다. 영상 index는 0부터, width source frame은 1부터 시작한다.

## 3. 알고리즘 수정

`lane_reference.py`에 `reference_normal_profile`을 추가했다. 기존 중심선 법선 폭 profile은 페어 폭의 진단·변화/만료 검사에 유지한다. **가상선 생성용 profile을 각 기준선별로 분리했다.**

기준선의 관측 위치 p(s)와 접선으로 단위 법선 n(s)를 계산하고, 올바른 방향의 광선 `p(s)+d*n(s), d>0`과 실제 반대쪽 관측 polyline 선분의 교점을 구한다. profile은 `(기준선 forward s, 기준선 법선 거리 d)`로 저장한다. 중심선 station이나 다른 좌표계의 폭을 그 자리에 대입하지 않는다.

- 관측 선분 바깥으로 연장하지 않는다. 양의 교점이 있는 가장 긴 연속 지지에서 최소 6개 샘플이 필요하다.
- source pair의 기준선별 profile·지지·단위·교점 수·연속 샘플 수·법선 단위 오차를 `width.reference_normal_profiles` 및 `width.normal_offset_validation`에 기록한다.
- `normal_offset_profile_source=OBSERVED_PAIR_REFERENCE_NORMAL_INTERSECTIONS`, station_definition=REFERENCE_FORWARD로 출처를 명시한다.
- 곡률/접힘/현재 ROI/기준선 이동/폭 급변 확인/프레임·시간 만료 조건을 유지한다. 실제 생성에는 해당 side의 관측 profile과 현재 기준선의 공통 지지만 사용한다.
- 관측 페어의 반대 경계 재현 비율 **0.15**를 그대로 검사한다. 실제 경계 정답 정확도와 해당 자기 일관성 검사를 구분한다.
- 교점 지지가 없으면 `NO_OBSERVED_NORMAL_INTERSECTION_SUPPORT`를 상세 근거에 기록하고, 유효 재현 오차는 출력하지 않는다. 기존 상위 차단 reason `REFERENCE_NORMAL_OFFSET_NOT_SUPPORTED_BY_OBSERVED_PAIR`는 호환성을 위해 유지한다.
- 실제 14개는 `reference_normal_profiles={}`, 허용 side 없음, 유효 재현 오차 없음으로 생성을 계속 차단한다. 미터 fallback·수평 이동·임계값 상향을 하지 않았다.

## 4. 수정 결과

### 실제 영상

동일 옵션(기준선/ROI 포함)으로 수정 전후 전체 파이프라인에 원본 361장을 실행했다.

| 항목 | 수정 전 | 수정 후 |
|---|---:|---:|
| OBSERVED_PAIR | 347 | 347 |
| SINGLE_REFERENCE | 14 | 14 |
| 실제 가상선 생성 | 0 | 0 |
| 미터 출력 | 0 | 0 |
| 기존 detection_mode/center_x_px/confidence 변경 | — | 0개 |
| debug 포함 replay 중앙값 | 19.43ms | 19.14ms |
| debug 포함 replay p95 | 21.36ms | 20.65ms |

시간은 동일 컨테이너에서 순차 replay한 wall-time이며 이미지 디코딩/인코딩·ROS는 제외한다. 작은 차이로 성능 개선을 주장하지 않는다. 신규 native 검출 조건을 완화하지 않았으며 raw 페어 손실도 없다.

실제 14프레임의 **위치 정확도 개선율은 산출할 수 없다**. 수정은 잘못된 station의 폭 적용과 지원 밖 거리의 의미를 바로잡았고, 측정 불가 상태를 명시했다. 실제 관측 교점/독립 라벨이 없어 수정 후 유효 재현 오차는 UNKNOWN이다.

### 합성 기하 및 전체 영상

원근 모양을 갖는 알려진 두 직선에서 기존 중심선 폭을 기준선에 적용하면 오차/폭 **0.5613566**, 수정 후 관측 교점 지지 내에서는 **0.0(수치 오차 수준)**이다. 이 예는 station/접선 불일치를 재현하는 상대 평면의 해석적 fixture다. 실제 MORAI 보정 또는 정확도 자료가 아니다.

별도 합성 94프레임 전체 영상 비교에서는 전후 추정 상태 분포가 같고 INFERRED_PAIR 48개를 유지했다. 알려진 반대 생성 경계까지의 중앙 거리:

| 합성 구간 | 수정 전 px | 수정 후 px |
|---|---:|---:|
| 직선 왼쪽/부분 가림 | 0 | 0 |
| 곡선 왼쪽 단독 | .033164 | .029632 |
| 곡선 왼쪽 부분 가림 | .028957 | .026831 |
| 곡선 오른쪽 단독 | .039035 | .042215 |

오른쪽 곡선 결과는 소폭 증가했다. 관측 curve fit/샘플링을 포함하므로 모든 구간 정확도 향상을 주장하지 않는다. 폭 급변 보류·만료 및 blank/pavement UNKNOWN을 유지했다. 실제 가림/곡선의 성공으로 합성 결과를 집계하지 않는다.

## 5. 로컬 패스 정합 상태 및 실시간 제약

검증된 REAL_CAMERA 보정과 독립 노면 기준점을 확보하지 못했으므로 이미지→노면→base_link→map의 실제 좌표 검증을 승인하지 않았다. `/planning/local_path` 및 Localization publisher 부재도 확인했다. 실제 횡방향 오차, 방향 차이, 변환 미터 오차 및 실제 도로 기준점 잔차는 모두 UNKNOWN이다. 기존 진단 전용 정합·미터 차단 테스트를 유지했다.

초기 5초 조사는 정상 영상 수신 중 수행됐다. 이후 마지막 격리 10초 실시간 검사는 영상 수신 0개로 **실패**했다. 당시 geometry는 WAITING_FOR_IMAGE 100개, 정합은 NO_FRESH_IMAGE 200개, 미터 출력은 모두 차단됐다. 후속 ROS graph 조회에서 `/camera/image/compressed` 토픽이 없었다. 센서 미수신의 외부 원인까지 확정하지 않았으며 MORAI/주행 노드를 재시작하지 않았다. 이 실행에서 실시간 처리율은 측정하지 못했다. 보존된 실제 영상의 replay 시간만 위에 보고한다.

## 6. 검증 및 재현 자료

최종 테스트 **114 passed**, perception colcon build **1 package finished**, git diff --check 통과. build/install/log는 `local_data/lane_normal_fix/`로 분리했다. 기존 의존 control/planning/morai 패키지는 기존 install을 사용했다.

주요 산출물:

- `morai_sensor_settings.json`, `camera_settings_estimate.json`: 저장 원본 및 승인되지 않은 보정 가설.
- `live_calibration/{evidence.json,timing_samples.json,first_camera.jpg}`: 실제 센서/시각 조사.
- `real_comparison/{summary.json,blocked_frames.md,blocked_frames.json,frames.jsonl}`: 동일 원시 관측 기하 비교.
- `full_replay_matched/`: 동일 옵션의 수정 전후 실제 361장 전체 pipeline 비교.
- `synthetic_matched/`: 동일 옵션의 합성 94장 전체 pipeline 비교.
- `live/`: 입력 부재로 실패한 마지막 실시간 검증 원시 결과.
- `tests_final.log`, `build_final.log`, `preservation_result.json`: 최종 검증·보존 근거.

초기 `full_replay/`, `synthetic_comparison/`은 구형 단계 비교 도구의 baseline 기준선 비활성 기본값을 사용한 탐색 실행이다. 최종 전후 수치에는 동일 옵션을 명시한 **matched** 산출물만 사용했다. 도구에 `--baseline-reference`를 추가해 전후 모두 기준선/ROI 기능을 켤 수 있게 했다.

컨테이너에서 ROS와 기존 install setup을 source하고 perception 소스를 PYTHONPATH에 둔 뒤 새 출력 경로로 실행한다.

```bash
python3 /workspace/tools/perception/estimate_morai_camera.py --settings /workspace/local_data/lane_normal_fix/morai_sensor_settings.json --output <후보 출력.json>
# 독립 측정 대응점이 있을 때만 --controls <측정.json> 추가. 출력은 여전히 미승인.
python3 /workspace/tools/perception/compare_lane_normal_fix.py --manifest /workspace/local_data/lane_reference_stage4/release_sequence/frames.jsonl --before /workspace/local_data/lane_normal_fix/lane_reference_before.py --output <새 비교 경로>
python3 /workspace/tools/perception/evaluate_lane_stability.py --stage4 --baseline-reference --manifest /workspace/local_data/lane_reference_stage4/release_sequence/frames.jsonl --baseline /workspace/local_data/lane_normal_fix/before_snapshot --output <새 replay 경로>
python3 /workspace/tools/perception/evaluate_lane_reference.py --baseline-reference --baseline /workspace/local_data/lane_normal_fix/before_snapshot --output <새 합성 경로>
```

남은 실제 검증에는 active renderer FOV 축/왜곡 규약, optical 프레임과 body 축의 독립 확인, 실제 노면 plane/높이 및 넓은 시야·거리의 독립 2D/3D 제어점이 필요하다. 이후 센서/Localization/local_path의 동시 기록에서 취득 시각 오차와 노면 거리별 오차를 검증해야 한다. 이를 확보하기 전에는 실제 가상선 성공이나 미터 정합을 승인하지 않는다.
