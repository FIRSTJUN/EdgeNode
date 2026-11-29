# 검증한 S4 v61 재현 설정

v61의 과거 10/15km/h 시험 YAML은 2026-11-29 프로젝트 정리에서 활성 설정과
혼동되지 않도록 제거했다. 당시 원본은
`local_data/s4_final_completion_20261118/final-v61-package/`의 보존 묶음에만
역사 자료로 남는다. 현재 실행에는 A~F 전용 launch와 설정을 사용한다.

검증 소스 Planning SHA: `c3ecbc84fd667e47e7ea125ac4f5c69b021a5f64ebd5ded0af2ca14c69d19e52`

검증 Perception SHA: `e6129c13bfbc6a128c3d64c3d4d77bd89c8e242f4dc25016bda328aa57937334`

`perception.yaml`은 당시 검증 파라미터 덤프로만 보존하며 현재 통합 스택의
실행 설정이 아니다. 현재 장애물 없는 기본 주행은
`s4_f_mixed_traffic.launch.py`의 60/30km/h 정책을 사용한다.

측량 도로 `/workspace/local_data/s4_final_completion_20261118/surveyed-roads-v37.json`의 SHA는 `7bead1955dc8adc6c343ed42b902234202c3fbac843e7caa6dda0b28ddfff0e0`다. 원본 지도·경로와 이 산출물은 결과 루트의 `final-v61-package`에 별도 보존한다. 원본 지도·대용량 bag·빌드 출력은 Git에 포함하지 않는다.

ROS2 Humble / Python3.10 / Ubuntu22.04의 검증 네이티브 `.so`는 위 패키지 `source-and-tools.tar.gz` 안의 원래 source 경로에 보존한다. 원본 SDK client·Python 의존성·프로토콜은 `morai-trial-runtime.tar.gz`를 `/tmp`에 풀면 복원된다. 기존 작업 트리는 초기화하지 않는다. 다른 환경에서의 빌드는 다음과 같으며, ABI·도구 체인을 바꾼 바이너리는 지문과 검증 결과를 다시 확인해야 한다.

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select edgenode_perception edgenode_planning edgenode_bringup
```

연결만 읽어서 확인하려면, sourced shell에서 다음 도구를 사용한다. 노드 재기동·파라미터 변경·주행 명령은 보내지 않는다.

```bash
python3 /workspace/tools/s4_verify_live_reception.py --seconds 20 --output /tmp/s4-live-reception-new.json
```

| 파일 | SHA-256 |
|---|---|
| `perception.yaml` | `f41a15e822e2fe5ca5b9317bcdd4437bfcadb386a7f7272a0363bb992ed2100f` |
