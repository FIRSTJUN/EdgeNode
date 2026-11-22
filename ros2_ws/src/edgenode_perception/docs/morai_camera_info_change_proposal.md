# MORAI 네이티브 CameraInfo 수정안 — 미적용

원인 조사 결과는 `camera_calibration_stability_review.md`와 `local_data/pedestrian_validation/calibration_review/native_camera_info_evidence.txt`를 참조한다. 관측한 R1.260701.H3 네이티브 CCamera 경로는 CameraInfo를 기본 생성한 뒤 Header.Frame_id만 채워 전송한다. 이는 영상과 같은 약 30Hz로 수신되는 K/D/R/P·해상도·stamp 0 메시지와 일치한다.

운영 시뮬레이터나 바이너리를 이번 작업에서 변경하지 않았다. 다음은 공급자/별도 개발 빌드에 대한 제안이다.

1. 이미지 취득 당시의 active renderer 해상도와 실제 projection/lens model에서 intrinsic을 얻는다. 저장 JSON의 기본값을 무조건 복사하지 않는다.
2. CameraInfo의 stamp를 대응 이미지의 원본 stamp로 맞추고, 렌즈 모델·실제 distortion·rectification·projection을 올바르게 채운다. 지원되지 않는 모델이면 미보정 상태와 이유를 유지한다.
3. `Camera-1` 장착 body 프레임과 optical 축을 명확히 구분한다. 필요하면 별도 optical TF를 정의하고 이미지/CameraInfo/교정 artifact의 frame convention을 일치시킨다. 기존 frame_id만 강제로 바꾸지 않는다.
4. Mono/raw와 rectified/stereo의 R/P 의미를 구분한다. CameraInfo의 D/R/P를 검증 없이 영행렬이나 identity로 채우는 방식으로 해결하지 않는다.
5. 실제 이미지의 해상도·취득 시각·좌표축과 여러 공통 2D/3D 기준점의 재투영을 별도 개발 환경에서 시험한다.
6. 현재 운영 노드와 센서 프로필을 임의로 교체하지 않는다. 변경된 설정/좌표축은 이전 검증 artifact와 호환된다고 가정하지 않고 hash와 측정 범위를 갱신해야 한다.

이 수정안은 적용·배포 명령이 아니며 새 CameraInfo publisher를 실행하지 않았다.
