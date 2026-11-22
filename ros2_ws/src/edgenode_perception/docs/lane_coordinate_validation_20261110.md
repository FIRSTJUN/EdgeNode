# MORAI 카메라 보정 및 차선–로컬 패스 정합 검증

2026-11-10. planning 유지. 새 브랜치·커밋·푸시 없음. MORAI/Bringup 재시작 없음. 기존 읽기 전용 관찰 노드 PID 3127을 유지했고 동일한 지속 관찰 노드를 중복 실행하지 않았다. 별도 수집·검증 노드는 제한 시간 후 종료했다. Localization/Planning/Control/APF 보존 대상 144개 파일 해시 변경 0개.

**정합 기능과 검증 도구를 보강했지만 실제 미터 오프셋 계산은 아직 승인할 수 없다. 독립 노면 기준점·검증된 optical 변환/왜곡 모델·현재 local_path가 없고, 마지막 검사 종료 후 MORAI native 장애도 재발했다. 미측정 값을 정확도나 calibration_verified=true로 바꾸지 않았다.**

## 완료 조건별 실제 결과

| 항목 | 이번 확인 결과 |
|---|---|
| 실제 카메라 설정 | 저장 해상도·focal·principal point와 기존 후보 일치. 실제 영상 640×480, body TF 위치/Pitch 일치. active renderer의 FOV 축·왜곡 모델은 미검증 |
| 보정 기준점 | 독립적인 영상 픽셀↔실제 노면 3D 대응점 0개 |
| BEV 재투영/거리 오차 | UNKNOWN. 실제 잔차 산출 근거 없음 |
| 실제 차선폭(m) | UNKNOWN/null |
| 실제 가상 경계선 | 최종 10초 기록에서 0개. 미보정 폭/관측 밖 연장으로 대체 안 함 |
| 로컬 패스 횡방향 오프셋(m) | UNKNOWN. 보정 미확보 및 local_path publisher/메시지 없음 |
| 실시간 처리 속도 | 성공한 최종 10초 구간에서 292장, 29.18장/초, callback 중앙값 19.97ms, p95 25.26ms. 이후 수신 중단을 별도로 확인 |
| 테스트/빌드 | 126 passed, perception colcon build 1 package finished, git diff --check 통과 |
| 남은 UNKNOWN | active renderer intrinsic/왜곡, optical 축/TF 검증, 실제 노면 plane/장착 높이, 거리별 정확도, 전체 TF/Localization/path 오차 예산, native 장애 원인/장기 안정성 |

## 기존 자료 대조와 현재 수집

`camera_calibration_stability_review.md`, `lane_maneuver_camera.example.json`, `lane_bev.calibration.example.json`, 기존 GroundBEV/기준선/정합 모듈, `lane_normal_calibration_followup_20261110.md`, `lane_intersection_reception_20261110.md`를 대조했다.

현재 MORAI 차량 저장 프로필을 읽기 전용으로 복사했다. SHA-256은 기존과 동일한 `050e1aab2cf246b8ecfaca1864566b55305fa9def03753604c1d6dfeb010c856`이다. `audit_lane_calibration_inputs.py`의 대조 결과:

- 저장 640×480, focalLengthpixel=320, principalPoint=(320,240): 기존 후보와 일치.
- 실제 수신 영상 크기: 640×480.
- Camera-1→base_link TF: 위치 약 (1.850000024,0,.980000019)m, RPY 약 (0,8.550001°,0). 기존 body transform 후보와 수치적으로 일치.
- 저장 cameraFOV=90°는 확인했지만 활성 renderer의 FOV 축은 확인하지 못했다. fx=fy=320, cx=320, cy=240와 HFOV 90°/VFOV 약 73.74°는 **기존 설정 기반 후보**로 유지한다.
- 저장 lensDistortion=[0,0,0]의 OpenCV 왜곡 모델/계수 대응은 UNKNOWN이다. D를 5계수 영벡터로 바꾸지 않았다.
- optical frame 후보 두 개가 없으며, .98m는 base_link 상대 z다. 노면에서 측정한 카메라 높이로 사용하지 않았다.

새 K/D/FOV 가설이나 임의 노면 plane을 만들지 않았다. 기존 `optical_from_camera`의 축 후보는 optical(right,down,forward)=(-body_y,-body_z,body_x)다. 기존 `base_from_camera`와 이 행렬의 역변환을 합성하는 관계만 명시했으며, 이를 실제 검증된 optical TF로 발행하지 않았다.

최종 5초 수집은 영상 **150개**, CameraInfo **150개**, IMU 247개다. CameraInfo 150개 모두 K/해상도/stamp가 0이었다. 영상 시각 map←base_link TF 조회는 **149/150** 성공했다. 첫 프레임의 map/base 및 camera/body 조회는 버퍼 범위에 없어서 UNAVAILABLE로 남겼다. latest TF로 대체하지 않았다. 나머지 실제 TF의 translation/quaternion과 질의/반환 정수 ns 시각은 `capture_final/timing_samples.json`에 저장했다.

관찰 노드는 **1개**였다. `/clock` 수신 0, use_sim_time=false이며 영상 수신 시각−stamp 중앙값은 약 3ms였다. 근접 IMU stamp와 영상 stamp의 차이는 취득 동기화 정확도를 증명하지 않는다. Localization odometry와 local_path 메시지는 0개다. map←base TF가 존재한다는 사실만으로 현재 Localization/path 출력을 승인하지 않는다.

## 독립 기준점이 필요한 데이터

가용 파일과 기존 보고서에서 같은 물리적 노면 지점을 나타내는 독립 2D/3D 대응점은 확보하지 못했다. 기존 사람/LiDAR 후보 투영이나 검출한 차선 자체를 노면 정답으로 재사용하지 않았다.

`local_data/lane_coordinate_validation/ground_control_request.json`에 실제 캡처 영상·SHA-256·정수 ns stamp·그 시각의 TF 조회 상태와 빈 측정 필드를 묶었다. 첫 영상의 TF는 UNAVAILABLE임을 그대로 기록했다. map 좌표로 측정할 경우 그 영상 시각의 TF가 확보된 기준 영상을 다시 수집해야 한다.

필요한 측정 자료는 다음과 같다.

1. 독립적으로 식별 가능한 노면 지점 최소 6개. 실제 사용할 거리 범위의 가까운/중간/먼 곳과 좌우에 고르게 분포시킨다.
2. 각 지점의 ID, 영상 픽셀 좌표, 실제 3D 좌표·단위·좌표계, 동일 기준 영상의 SHA/stamp, 측정 불확실성. map 좌표라면 동일 시각의 map/base 변환이 필요하다.
3. 실제 노면 plane의 원점·forward/left basis와 장착 높이의 측정 근거. base_link z를 노면으로 가정하지 않는다.
4. 활성 intrinsic/왜곡 모델과 body/optical 축 관계를 확인한 근거. 기존 후보의 verified=false만 바꿔 제출하는 것으로 검증을 대신하지 않는다.
5. 검증된 뒤 local_path와 비교하려면 같은 시간 기준으로 발행된 map 프레임 local_path 기록이 필요하다. 이번 작업에서 이를 위해 주행 Bringup을 시작하지 않았다.

기존 `config/lane_bev.calibration.example.json` 스키마를 계속 사용한다. 실제 측정·별도 검토를 거친 artifact에만 independent ground controls와 검증 근거를 채운다. 검토 영상에 기준점 표시가 필요하면 validation.reference_image_sha256도 함께 기록한다.

## 기존 BEV 보강

GroundBEV의 검증 게이트와 3px 재투영 기준을 유지했다. 기존 독립 ground-control 검증이 통과한 경우에만 동일한 ray/노면 교차 함수를 재사용해 다음을 추가 기록한다.

- 알려진 ground_control_base_m, image_control_px와 BEV 역복원 base 좌표.
- 기준점별 재투영 픽셀 오차, 3D/forward/left 복원 오차.
- base 원점에서의 실제 기준점 XY 거리와 가까운 절반/먼 절반별 최대·RMS 잔차.
- 검증점의 forward/left 범위와 evidence ID.

이 값은 **기준점 잔차**이며 전체 차선/로컬 패스 오차의 상한이 아니다. 전체 오차 추정은 TF/Localization/노면/검출 오차 예산이 없어 계속 null이다. 유효 보정이 없는 현재 실제 영상에는 위 미터 잔차를 생성하지 않는다.

기존 BEV panel에 plane F/L 거리 격자, 관측 경계·미터 가상선 구분, 측정된 normal width, 유효 영역을 추가했다. base_link 원점의 plane 투영 위치도 계산하며, 기본 BEV crop(앞 1–30m)에 원점이 없으면 outside raster라고 표시한다. 실제 위치와 다른 곳에 차량 마커를 놓지 않는다.

기준점 마커는 **검증 artifact의 reference_image_sha256과 현재 영상 해시가 일치할 때만** 표시한다. 과거 검증점이 차량 이동 후 현재 노면의 실제 랜드마크인 것처럼 보이지 않게 했다. 현재 미보정 영상에서는 거리 격자·기준점·폭 수치를 그리지 않고 UNCALIBRATED panel을 표시한다.

`bev_review/camera_and_bev.jpg`는 실제 입력과 해당 UNKNOWN panel이다. 한 독립 영상을 시간 확인용 여러 프레임으로 반복 입력하지 않았다. 합성 카메라 테스트의 잔차와 그림을 실제 MORAI 정확도로 보고하지 않았다.

## 기준선·가상선 및 좌표 정합

기존 14프레임의 픽셀 법선 실패를 우회하지 않았다. 검증된 BEV가 있으면 기준선의 지지 구간 안에서 측정한 기준선별 법선 폭 profile을 사용하고, 접선/법선·곡률·접힘·ROI·폭 이력 유효성을 검사하는 기존 코드를 재사용한다. 현재 반대 경계가 없어도 **이전 유효 관측 페어에서 얻은 미터 폭 이력**이 남아 있으면 가상 경계를 생성하는 기존 설계를 유지했다. 기본 폭이나 근거 없는 외부 폭을 주입하지 않았다. 지지·폭·시각이 부족하면 UNKNOWN이다.

`lane_coordinate_diagnostics.launch.py`는 enabled=false가 기본이다. 명시적으로 켜면 기존 LaneDetectionNode와 정합 노드에 같은 보정 artifact와 같은 use_sim_time을 전달한다. 관찰 노드나 Localization/Planning/Control/APF를 실행하지 않는다. BEV example도 설치 패키지에 포함되도록 보강했다.

정합은 기존 이미지→노면→base_link→map 및 최근접 패스 선분 투영을 재사용한다. 진행 방향의 왼쪽이 양의 오프셋이고, 방향 차이는 lane heading−path heading을 [-π,π]로 감싼 값이다. 결과는 진단 JSON만 발행하며 경로·차량 명령은 발행하지 않는다.

이번 보강 사항:

- 원본 영상 stamp를 정수 ns와 JPEG SHA로 보존한다. optical/base와 map/base TF는 이 **동일한 정수 ns**로 조회한다. 예전 초 단위 입력은 호환하되 모순되는 ns/초 조합은 거부한다.
- 검증을 통과한 결과에는 plane/base/map 중심 좌표, 최근접 패스 좌표/index/fraction, 좌우 오프셋, 방향 차이, 측정/패스/TF 시각과 transform_valid를 기록한다.
- UNKNOWN에도 측정 시각과 calibration/path 입력 유무를 남겨 차단 근거를 영상에 연결할 수 있게 했다.
- 경로가 만료되거나 프레임이 바뀌면 cached VALID 결과도 제거한다.
- calibration control residual을 별도 성분으로 표시하되 전체 error_estimate_m은 실제 예산 없이는 null이다. 신뢰도를 교정된 확률처럼 표시하지 않는다.

실제 마지막 정합 결과는 344건 모두 UNKNOWN이었다(NO_FRESH_IMAGE 1, NO_MATCHING_VERIFIED_CALIBRATION 343). 시간 식별이 가능한 343건에서 calibration_available=false, local_path_available=false였고 모든 미터 좌표/오프셋은 비어 있었다. heartbeat 포함 메시지 수이며 영상 수와 다르다.

## 실시간 상태와 남은 native 장애

새 관찰 노드를 중복 실행하거나 MORAI/Bringup을 재시작하지 않았다. 기존 수신 관찰 노드는 PID 3127로 유지했다. 실제 카메라/TF 수집 및 10초 OpenCV 검사는 성공했다. JPEG debug와 baseline 비교를 끄고 `/validation/*`에 격리한 최종 검사 결과는 292장, 29.18장/초, callback 중앙값 19.97ms/p95 25.26ms다. 보정 후 실제 미터 계산의 처리율은 아직 측정하지 못했다.

**검사 종료 후 수신이 다시 멈췄다.** 마지막 관찰 스냅샷은 카메라 74,017장 누적, source age 약 146초였고, Simulator 로그의 native stacktrace 1개와 새 Vulkan Submissi 장애 프로세스를 확인했다. native 장애의 정확한 내부 원인은 확정하지 않았다. 성공했던 처리 구간을 현재 안정적인 연속 수신 상태로 보고하지 않는다. 기존 관찰 유지가 영구 해결이라는 주장도 하지 않는다. 요청한 운영 유지 원칙에 따라 이번 작업에서는 재시작·드라이버/바이너리 변경을 하지 않았다. `Simulator_native_failure.log`와 `observer_final.json`에 근거를 보존했다.

## 테스트·빌드와 실행 준비

126개 테스트는 기존 차선/BEV/EDLines/기준선·가상선/정합 회귀와 새 기준점 역오차·거리별 잔차, 기준 영상 일치, ns 보존, 잘못된 timestamp 거부, cached path 무효화, 후보 설정 대조를 포함한다. 실제 MORAI 정확도 시험으로 합성 테스트를 집계하지 않았다. perception colcon build 성공, 새 launch의 기본 비활성 인자 표시도 확인했다.

관찰 노드가 이미 실행 중이면 추가 실행하지 않는다. 보정이 검증된 후에만 다음 진단 실행을 사용할 수 있다(기존 운영 launch에 자동 추가하지 않음).

```bash
ros2 launch edgenode_perception lane_coordinate_diagnostics.launch.py enabled:=true calibration_path:=<검증된 artifact 경로> use_sim_time:=<실제 시간 설정>
```

검증 도구 `validate_lane_alignment_live.py --calibration <artifact>`도 같은 파일을 두 모듈에 전달한다. 미승인 example을 넣은 실제 검사에서는 calibration_loaded=false와 미터 출력 차단을 확인했다. renderer/광학/노면 기준점과 stamped local_path가 확보되기 전에는 이 진단을 실제 도로 거리·주행 허가로 사용하지 않는다.

산출물은 `local_data/lane_coordinate_validation/` 아래의 `current_sensor_settings.json`, `calibration_audit.json`, `ground_control_request.json`, `capture_final/`, `bev_review/`, `live_final/`, `tests.log`, `build.log`, `launch_args.log`, `preservation_result.json` 및 native 장애 근거 파일이다.
