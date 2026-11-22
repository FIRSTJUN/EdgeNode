# Sonata 차체 후보 점군 비교

현재 기능은 기록 재생/진단 전용이다. 차체 영역에 들어간 점이라는 사실만으로
자차 반사임을 확인할 수 없으므로 운영 LiDAR/점유/Control에는 연결하지 않는다.
`operational_enabled: true`는 검증되지 않은 활성화로 거부한다. 기존 차체 제거
필터와 근거리4개 위험 점유, 안전 게이트 및 추월 제한은 변경하지 않는다.

설정: `config/vehicle_self_filter.candidate.yaml`.
저장 Sonata 폭2.103m를 사용한 Y 범위는[-1.0515,1.0515]m다.
X[-1.116209,3.798295]m, Z[-.334000,1.110967]m는 저장 prefab-root 범위의
후보값이며 root→base_link가 미검증이다. 실제 base_link 차체라고 승인하지 않는다.
입력은 원본 시각의 rigid TF로 base_link로 변환하고 원본 배열은 수정하지 않는다.
원본 PointCloud2 bytes와 intensity는 기록에 그대로 보존한다. RViz용 파생 XYZ
점군은 별도 이름의 진단 토픽으로만 게시한다.

미확인0.35m 복셀[8,-2,1],[8,-1,1],[8,0,1],[8,1,1]의 모든 반환점은
진단 결과에서도 보존한다. 같은 보호 영역의 새 반환점도 무조건 삭제되지 않는다.
폭 내부라도 X/Z 범위 밖의 전방·측방·높은 장애물은 유지한다. 후보 박스 내부의
다른 물체를 기하만으로 식별할 수는 없다. 따라서 후보 제거 결과는 안전 근거가 아니다.

## 실제 기록 비교

2026-11-12 02:37:33.078 KST의 해시 검증된 저장 스캔을 사용했다.
현재 시점의 실시간 결과로 표시하지 않는다.

- 원본28800점, 후보 박스4233점, 보호 반환점181점.
- 진단에서4052점 제외,24748점 보존. 운영 제외0점.
- 기존 점유 처리기를 동일 입력/설정으로 재실행한 전후 점유214개로 완전 동일.
- 경로 교차4개 →4개, PATH_BLOCKED → PATH_BLOCKED.
- 보호 셀별 반환점38/52/53/38개, 제외된 반환점 모두0개.

이 결과는4052개가 자차 반사임을 증명하지 않는다. 실제 활성 collider, 기준점,
ray-hit 객체 ID 또는 독립적인 물체 대응 검증이 확보되기 전에는 운영에 적용하지 않는다.

## 사용

autonomous 컨테이너에서 기존 ROS 환경을 source한 뒤:

```bash
python3 /workspace/tools/perception/compare_vehicle_self_filter.py \
  --capture-dir /workspace/local_data/path_unknown_audit_20261112 \
  --config /workspace/ros2_ws/src/edgenode_perception/config/vehicle_self_filter.candidate.yaml \
  --design /workspace/local_data/shadow_live_avoidance/design.json \
  --output /workspace/local_data/vehicle_self_filter_20261112/comparison.json
```

`--publish`를 추가하면 별도 기록형 RViz 토픽을 발행한다. 동일 토픽 발행자가
이미 있으면 중복 실행을 거부한다. 현재 한 인스턴스가 실행 중이므로 재실행할
필요가 없다. 기존 MORAI/Bringup/RViz는 재시작하지 않았다.

- `/diagnostics/vehicle_self_filter/original_points`: PointCloud2
- `/diagnostics/vehicle_self_filter/diagnostic_points`: PointCloud2
- `/diagnostics/vehicle_self_filter/removed_candidate_points`: PointCloud2
- `/diagnostics/vehicle_self_filter/markers`: MarkerArray
- `/diagnostics/vehicle_self_filter/summary`: String

RViz fixed frame=base_link, reliable/transient-local QoS.
회색=원본, 청록=진단 보존, 자홍=제거 후보, 빨강=미확인4개 보존,
주황=미검증 차체 후보. 설정은
`local_data/vehicle_self_filter_20261112/self_filter.rviz`에 있고 실제 RViz에 로드했다.
기존 표시 파일 사본도 같은 폴더에 보존했다.

검증: 관련 테스트47개 통과, Perception 분리 빌드 성공0.77초.
실제 원본 기록·운영 점유 입력·차량 제어에는 변화가 없다.
