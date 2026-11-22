# D97 원본 지면 seed 검색 최적화

D는 미완료이고 E/F는 시작하지 않았다. D96은 동일 실제 배치에서 추월 진입·유지·복귀까지 진행했으나 원래0.6초 source 안전 한도를 넘겨 실패했다. 원시 IMU·Localization·Ego 수신은 계속됐고 후방 검출 계산과 대기가 누적됐다. [D96 실패 분석](s4_d_follow_geometry_refresh_d96.md)을 유지한다.

변경은 D 전용 지면 판정의 이웃 검색에 한정한다. 기존 KDTree 최근접점 검색 대신 원본 XY 점을 격자로 조회해 같은 반경 안에 원본점이 있는 seed를 찾는다. 부동소수점 경계의 경쟁은 원래 SciPy 검색으로 다시 판정한다. 선택된 seed의 원래 순서, 전체 포인트, 군집, 평면 가중치·최소 seed 수·rank·기울기·잔차 한도와 장애물 유지 규칙은 그대로다. 포인트 생략·다운샘플링·ROI 축소·센서 주기 변경이 없다.

새 `ground_neighbors.py`와 `_ground_native.cpp` 및 별도 생성 바이너리를 사용한다. 소스와 바이너리 SHA를 D 지문에 포함한다. `native_ground_neighbors:=true`를 명시한 D 직렬 입력 검출기에서만 적용하며 기본값은false다. v61/A/B/C 완료 소스, 기존 기본 S4 Launch, 기존 센서 구성과 프로필을 변경하지 않았다. D96의 준비 경로 갱신과8m 준비 거리는 별도 D97 프로필로 복사했다. 추월 진입·충돌·지도·차체·경계·조향·횡가속도·후방·8m 복귀·0.5/0.6초 source 검사와20km/h 예측 상한은 유지한다.

## 종료된 실제 원본 비교

`tools/s4_d_ground_neighbors_shadow.py`로 D96 실제 진입 구간과 실패 직전 구간의 세 시야18개 시각을 비교했다. 군집·중심·점 수·상자·지면 통계가 모두 같고 최종 다각형 차이0m였다. 원본 포인트 SHA도 유지했다. 실패 직전 후방 계산은88.675→36.729ms, 해당 구간 후방 중앙값은64.298→33.735ms였다. 진입 구간의 main 중앙값은36.860→24.105ms였다. 이 값은 오프라인 검출 계산 시간이며 실제 주행 완료나 전체 callback 시간으로 주장하지 않는다.

R1 고정 실행본 회귀는1007통과·2실패·6오류였다. 새 파라미터를 중복 선언한 D 연결 오류와 그 뒤 ROS context 초기화의 연쇄 오류다. 기존 Planning fixture61실패와 구분한다. 회귀 기동 차단이 작동해 R1은 D 스택·실제 주행을 시작하지 않았다. 실패 XML과 영수증을 보존했다. 중복 선언을 제거하고 실제 ROS 노드의 옵션false/true 생성·원래0.25초 보간·0.6초 source 한도·제어0 검사를 추가했다. R2 관련61개가 통과했다. 원본 비교 계산 모듈과 바이너리는 R1과 바이트 동일하므로18개 시각 비교를 재사용한다.

R2 고정 실행 지문은 `924b4023b1702ad590c9bdc0b23e3f4fee6308c223b6b158209d74c60db87871`이다. 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d97_ground_neighbors_r2/`, R1 원본 비교·실패 회귀는 같은 상위 폴더의 `d97_ground_neighbors_r1/`에 있다. R2의 `frozen-runtime-receipt.json`이 소스·세 native 바이너리·Launch·프로필·빌드 설정·묶음 SHA 및 복원 명령을 연결한다. R2 선정 전체1017검사는172.00초에 오류·실패·skip 없이 통과했다. 세 검출기에서 ground 옵션true와 고정 ground 바이너리의 실제 메모리 매핑,11프로세스16MiB 소켓, 실제 브레이크 ACK·제어1개를 확인했다. 정지90초·동일 실패 배치는 새 결과로 판정한다.

## D97 실험 기동

현재 실행 중인 스택의 비활성·실제 정지와 소유 종료·제어 발행자0을 확인한 뒤 실행한다. 다음 명령은 개발 실험용이며 D 완료 인증 명령이 아니다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d97_ground_neighbors_r2/runtime:$PYTHONPATH
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_ground_neighbors_d97.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2 \
  native_support_bounds:=true \
  native_ground_neighbors:=true
```

실제 파라미터와 세 검출기의 `/proc/PID/maps`에 고정된 bounds·ground 바이너리가 적재됐는지 확인한다. 실제 수신 소켓16MiB·현재 Wi-Fi 바인딩·브레이크 ACK·고정 센서 SHA·제어1개·정지90초 최대0.35초/READY100%/새HOLD0을 통과해야 출발한다. 미해결 D 원본은 삭제하지 않는다. D의 반복3배치·기대 추종·정적 Lane/Offset/자연 복귀 및 최종 안전 감사를 마친 뒤에만 D 완료 커밋과 데이터 정리·E→F→통합을 진행한다. push는 수행하지 않는다.

## R2 첫 실제 배치 검증

선정1017검사172.00초·두 패키지 빌드·19파일 SHA 보존이 통과했다. 실제 세 검출기의 ground/bounds 바이너리 고정 적재·새 파라미터·11프로세스16MiB 소켓·실제 브레이크 ACK·제어1개를 확인했다. 정지90초는856쌍·최대0.155초·READY100%·새HOLD0으로 통과했다.

같은 A301 시작5m/NPC25m K5 10km/h의 실제 시험은4.53초 진입→12.27초 옆 차선 유지→24.10초 복귀→29.72초 NORMAL로 이어졌다. NORMAL 복귀 후 실제·목표18km/h 이상을3.06초 유지했다. 진입 속도 중앙값18.02km/h, 유지19.98km/h, 복귀19.99km/h였다. 복귀 중 최대 matched source age는0.277545초로 이전 실패0.600817초와 구분된다. 센서·충돌·빈 경로·B2·C3·도로 포함6종 위반0이며 독립6감사와 신원 감사가 모두 통과했다. 실제 최소 복귀 앞 간격17.293m, 이동차체 최소 여유2.383m, 후방139관측 위치오차p95 0.572m, 단일ID·관측 연결100%였다. 실제 정지·장면 복원과 원본 수신·판단 광선 보존도 통과했다.

이 결과는 첫 배치 통과다. 나머지2개 난수 배치, 기대 추종과 정적 Lane/Offset/자연 복귀 실주행 회귀·최종 감사가 끝나기 전 D 완료로 판정하지 않는다. [현재 증거 SHA](validation/s4_d_d97_checkpoint_evidence.json)를 따른다.

## 난수 반복 첫 배치 실패와 후속 분석

seed2026112066의 시작5.960m/NPC26.394m 배치는 진입·유지·복귀까지 진행했으나 약32.3초에 source age0.600275초로 안전 정지했다. 최고20.269585km/h, 충돌·빈 경로·B2·C3·도로 포함 위반0, source HOLD1이다. 신원 감사는 통과했다. 이후 반복은 자동 중단됐고 세 번째 배치는 실행하지 않았다. 첫 고정 배치 성공을 반복3배치 통과로 확대하지 않는다.

해당 원시 IMU/Localization 최대 간격0.077초·Ego0.080초이며 DDS 전달 최대는약3.02ms 이하다. 후방 검출 지연은 약0.10~0.16초로 줄었다. 실패 callback의 보존 관측 검사174.04ms·PP검사73.56ms·전체 검증301.70ms가 기록됐다. 처음 소스가 guard에 도착한 시각부터 source age는 이미0.228810초, 남은0.6초 여유는 최대0.371190초였다. 최신 정상 비용 중앙값 예산만으로 이 입력의 계산을 시작한 뒤 만료됐다. D98은 계산을 생략하거나 시각을 갱신하지 않고, 활동 중 계산 시작 여유를0.40초로 강화하는 별도 프로필을 검토한다.

종료 원본297시각으로 메모리 계산 비용만 별도 재구성했으며 실제 Planning callback의 완전 재현이나 새 안전 검증으로 주장하지 않는다. 실제 정지·브레이크·P단·장면 복원 후 D 소유 스택을 종료해 제어0을 확인했다. D는 미완료, E/F 미착수다. 관련 실패·계층 시각·비용·정지 영수증을 현재 증거 목록에 추가했다.
