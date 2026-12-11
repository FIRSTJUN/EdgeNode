# 신호등 YOLO 5클래스 모델

`weights/best.pt`는 신호등을 탐지하는 Ultralytics YOLO26n 체크포인트입니다. 탐지 클래스의 ID와 이름은 [classes.yaml](classes.yaml)에 있습니다. 클래스 이름은 체크포인트에 저장된 대소문자를 따릅니다.

## 무결성 확인

저장소 루트에서 다음 명령을 실행합니다.

```bash
cd models/traffic_light_left_turn/train_v1
sha256sum -c SHA256SUMS
```

## 이미지 추론

위 모델 디렉터리에서 실행합니다. `/path/to/image.jpg`를 실제 입력 이미지 경로로 바꿉니다.

```bash
python -m pip install ultralytics==8.4.208
yolo detect predict model=weights/best.pt source=/path/to/image.jpg imgsz=640 device=cpu
```

추론 결과에는 탐지 상자, 클래스와 신뢰도가 포함됩니다. 결과 이미지의 저장 경로는 명령 출력에 표시됩니다.

## 학습 설정

[args.yaml](args.yaml)은 학습 실행에서 저장된 원본 설정입니다. 재학습할 때는 `data`, `project`, `save_dir`의 경로를 환경에 맞게 설정하고 학습 데이터셋을 별도로 준비합니다.
