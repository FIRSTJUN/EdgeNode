# 차선 조명 보강·동적 ROI 개발 검증 — 2026-11-10

현재 로컬 `planning` 브랜치에서 구현했다. 호스트 `/home/han/EdgeNode/ros2_ws`는 컨테이너의 `/workspace/ros2_ws`에 해당한다. 새 브랜치·커밋·푸시는 만들지 않았다.

## 1. 수정 파일

- `edgenode_perception/lane_mask_color.py`: 기존 CLAHE+Sobel 마스크 유지, LAB 밝기 CLAHE·지역 밝기 대비·저채도 흰색 증거 추가. 보강은 원본 지역 평균 밝기 70 미만의 어두운 노면에 제한한다. 노란색 HSV V 하한 70→35는 개선 모드에서만 적용한다.
- `edgenode_perception/lane_tracker.py`: 개선 모드에서 밝기 비례 양측 대비 검사, 짧은 지지 구간(영상 높이 8% 미만)의 문자 후보 및 영상 너비 75%를 넘는 다중 차선 페어 억제. 원본 색상으로 검증하며 보정 색상을 색상 증거로 사용하지 않는다.
- `edgenode_perception/lane_roi.py` (신규): 정규화 ROI, 관측 차선 양쪽 한 차선 폭의 인접 탐색, 도로 높이 제한, 연속 3회 페어 소실 후 확장, 프레임당 좌표 변화 제한.
- `edgenode_perception/lane_pipeline.py`: 기능 선택·ROI 연동·진단·소실 시 이력 만료·설정 검증.
- `edgenode_perception/lane_detection_node.py`: 기존 토픽 보존, 선택형 기준 알고리즘 디버그 스트림과 비교 메타데이터 추가, 진단 노드 정상 종료 처리.
- `config/lane_detection.kcity.yaml`: 새 기능 선택값과 파라미터. `enabled: false` 유지. 실행 시 명시적으로 활성화한다.
- `test/test_lane_illumination_roi.py` (신규): 조명 0.45/0.7/1.0/1.3배, 그림자, 균일한 밝은 노면, 문자, 비도로 영역, 15프레임 소실, ROI 확대·스케일링·설정 오류 회귀 테스트.
- `tools/perception/evaluate_lane_stability.py`: 기존/조명만/ROI만/둘 다의 동일 영상 비교. 독립 이미지에서는 시간적 지표를 계산하지 않는다.
- `tools/perception/probe_lane_camera.py`, `validate_lane_live.py` (신규): 수신 전용 센서 점검과 제한 시간의 디버그 토픽 검증.
- 본 검증 문서.

## 2. 기존 알고리즘과의 차이 및 한계

`lane_mask_legacy.py`는 작업 전 스냅샷과 바이트 단위로 동일하다. `KCITY`의 `illumination_enabled=False`, `dynamic_roi_enabled=False`가 기존 비교 모드다. 노드의 `compare_baseline_debug`는 기본 false이며, true일 때 별도 상태의 기존 알고리즘을 같은 입력에 실행한다.

기존 ROI는 이미 좌우 전체 영상이었다. 가로로 영상 밖까지 넓힐 수는 없으므로 인접 차선 탐색은 영상 내에서만 수행한다. 개선 ROI의 도로 높이 범위는 0.40–0.68이며, 일반 탐색은 0.43–0.68에서 시작한다. 기존 하단 0.72는 이 카메라의 보닛을 포함해 줄였다. 페어 소실이 3프레임 지속되면 위쪽으로 점진 확장한다. 관측 페어를 얻으면 양옆 한 차선 폭까지 포함하는 검색 구간을 목표로 삼고, 모든 ROI 경계 변화는 프레임당 정규화 좌표 0.015 이하다. 영상 크기가 바뀌면 상태를 초기화한다.

현재 프레임에서 차선 증거가 없으면 이전 차선·중앙을 출력하지 않는다. 페어 관측 없이 12프레임이 지나면 이전 페어·너비 추정·단일 차선·경계 연결 이력을 지운다. ROI 자체는 검색 영역이며 과거 차선 위치의 출력이 아니다.

비도로 영역 억제는 이 카메라의 높이 범위와 양측 대비·길이·폭·기하 필터에 의존한다. 도로 분할이나 지면 보정은 아니므로 연석·화살표·교차로 경계의 오선택을 완전히 제거하지 못한다. ROI 높이값은 카메라 장착이 바뀌면 재검증해야 한다.

## 3. 같은 입력의 비교 결과

정답 라벨 없음. 아래 수치는 검출 관측 횟수이며 정확도·precision·recall이 아니다. 12장의 기존 기록 이미지는 서로 다른 장면이어서 각 이미지마다 상태를 초기화했다. 새 수신 영상은 12초짜리 한 장면의 연속 361프레임이다. 두 모드에 동일한 저장 영상을 입력했고 SHA-256으로 입력을 기록했다. 첫 12초 기록은 JPEG 재저장을 거쳤으며 양쪽 알고리즘이 같은 재저장본을 사용했다. 이후 probe 도구는 원본 압축 payload를 그대로 저장하도록 했다.

| 연속 361프레임 모드 | 왼쪽 | 오른쪽 | 양쪽 | 신뢰도 중앙값 | 처리 중앙값 / p95 ms |
|---|---:|---:|---:|---:|---:|
| 기존 | 361 | 293 | 293 | 0.588 | 8.56 / 9.37 |
| 조명만 | 361 | 346 | 346 | 0.610 | 11.98 / 12.83 |
| ROI만 | 361 | 294 | 294 | 0.588 | 8.72 / 9.63 |
| 조명+ROI | 361 | 346 | 346 | 0.610 | 11.70 / 12.56 |

| 기존 기록 12장 모드 | 왼쪽 | 오른쪽 | 양쪽 | 신뢰도 중앙값 | 처리 중앙값 / p95 ms |
|---|---:|---:|---:|---:|---:|
| 기존 | 3 | 10 | 2 | 0.178 | 8.36 / 11.61 |
| 조명만 | 4 | 7 | 1 | 0.176 | 10.98 / 13.58 |
| ROI만 | 3 | 10 | 2 | 0.178 | 9.07 / 11.16 |
| 조명+ROI | 4 | 7 | 1 | 0.176 | 10.93 / 39.90 |

연속 영상의 오른쪽 관측↔소실 전환은 98→28회, 최장 연속 소실은 4→2프레임이다. 그러나 공통 지지 높이에서 측정한 연속 관측 위치 변화의 중앙값은 0.077→0.098px, p95는 0.309→1.041px로 증가했다. 왼쪽 변화는 중앙값 0.036px, p95 0.111px로 동일하다. 관측 횟수 증가가 모든 안정성 지표 개선을 의미하지 않는다. 검출 위치를 부드럽게 보이게 하려고 결과를 덮어쓰지는 않았다.

기존 기록 장면에서 양쪽 관측은 2→1장으로 줄었다. 정답 라벨이 없으므로 이를 오검출 감소나 정확도 저하로 단정하지 않는다. 육안 비교에서는 0000의 연석/노면 경계를 오른쪽 후보로 선택하는 현상이 두 모드 모두 남고, 0003의 넓은 경계를 페어로 묶던 결과는 개선 모드에서 단일 추정으로 바뀌었다. 0005의 중앙선·오른쪽 표식 페어는 유지된다. 교차로·화살표·횡단보도에서는 여전히 UNKNOWN 또는 단일 추정이 많다. 이러한 사례는 별도 정답 표기가 필요하다.

처리시간은 Python 3.10.12 / OpenCV 4.5.4 컨테이너에서 process(debug=True)를 감싼 wall-time이며 디버그 렌더링을 포함한다. JPEG 디코딩·인코딩과 ROS 전송은 포함하지 않는다. 고정 실행 순서의 소규모 측정이므로 실시간 처리 보장이나 벤치마크 일반화는 하지 않는다.

## 4. MORAI 실시간 카메라

- `/camera/image/compressed`: MoraiSimNode 발행, BEST_EFFORT / VOLATILE. 12.010초 동안 361프레임 모두 디코딩, 640×480, frame_id=Camera-1, 약 30.06Hz.
- 영상 stamp는 양수이며 단조 증가. 수신 wall-time과 stamp의 차이는 중앙값 0.872ms, p95 1.343ms, 최대 1.711ms. `/clock`은 토픽과 메시지 모두 관측되지 않았고 진단 노드는 use_sim_time=false. 이 세션에서는 wall-clock과 맞는 stamp가 관측되었다.
- 최종 10초 진단 실행: 기존 디버그 277개, 개선 디버그 276개. geometry 메시지 370개 중 370개가 FRESH. heartbeat 메시지 수는 고유 영상 수가 아니다.
- 두 알고리즘·JPEG 출력까지 포함한 노드 callback 처리 중앙값 27.66ms. 입력 약 30Hz보다 디버그 출력은 적으므로 프레임 누락 없는 처리를 주장하지 않는다.
- 기존 디버그: `/perception/debug/lane_baseline/compressed`, 개선 디버그: `/perception/debug/lane_image/compressed`. 원본 이미지 header를 유지한다. 검증 노드는 종료했으며 운영 노드·센서·차량 설정은 변경하지 않았다.

## 5. 테스트·빌드 및 범위

- 차선 관련 pytest 50 passed. 기존 API·ROS 동작 회귀 39개와 신규 11개를 포함한다.
- `edgenode_perception` colcon build 성공. 별도 build/install/log는 `local_data/lane_illumination_roi/` 아래에 두고 기존 ROS 설치 패키지를 의존성으로 사용했다. 처음 독립 빌드의 미해결 의존성은 기존 설치 setup을 source해 해결했다.
- 기존 Localization·Planning·Control·APF 소스는 백업 커밋 `5dcdb0d`와 동일함을 확인했다. `/ctrl_cmd` 발행 구조를 바꾸거나 새 제어 발행자를 실행하지 않았다. BEV·EDLines·차선 변경 경로는 구현하지 않았다.

## 6. BEV 전에 확보할 카메라 정보

이번 추가 관측에서 CameraInfo는 91개 수신했지만 width/height=0, K 모두 0, D 비어 있음, distortion_model 비어 있음, stamp=0이었다. CameraInfo가 존재한다는 이유로 유효한 교정값으로 사용할 수 없다.

필요 정보: 실제 640×480 렌더러의 fx/fy/cx/cy 또는 검증된 FOV와 projection, 렌즈·왜곡 모델 및 D, raw/rectified 구분과 R/P 의미, 영상과 동기화된 CameraInfo stamp, Camera-1의 optical 축 정의, 차량/도로 프레임 대비 카메라 높이·pitch·roll·yaw·위치, 평지에서의 여러 2D–3D 대응점과 거리 검증, 경사·차체 자세 변화 처리 범위. 저장된 센서 JSON의 장착값을 검증 없이 homography에 넣지 않는다.

## 결과 파일과 재현

- `local_data/lane_illumination_roi/acceptance_sequence/{summary.json,frames.jsonl,*_before.jpg,*_after.jpg}`
- `local_data/lane_illumination_roi/acceptance_scenes/{summary.json,frames.jsonl,review_0.jpg,review_1.jpg}`
- `local_data/lane_illumination_roi/acceptance_live_topics/{summary.json,reports.jsonl,baseline_*.jpg,improved_*.jpg,node.log}`
- `local_data/lane_illumination_roi/{live_probe,calibration_probe}/probe.json`
- 기존 구현 스냅샷: `local_data/lane_illumination_roi/baseline_snapshot/edgenode_perception/`
- 빌드 기록: `local_data/lane_illumination_roi/build_acceptance.log`

컨테이너에서 `/opt/ros/humble/setup.bash`를 source하고 `PYTHONPATH=/workspace/ros2_ws/src/edgenode_perception:$PYTHONPATH`를 설정한다. 비교 도구에 `--manifest`, `--baseline /workspace/local_data/lane_illumination_roi/baseline_snapshot`, 새 `--output`, `--improvements`를 전달한다. 독립 장면에는 `--independent-images`를 추가한다. 실시간 진단은 `validate_lane_live.py --seconds 10 --output <새 경로>`로 실행한다. 비교 데이터·이미지·빌드 산출물은 소스 커밋 대상이 아니다.
