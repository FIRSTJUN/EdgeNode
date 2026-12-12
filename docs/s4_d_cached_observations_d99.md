# D99 관측 도형 속성 재사용과 Planning 대기 간격

D98의0.40초 시작 여유만으로는 실제 출력 갱신 기준을 만족하지 못했다. 센서 READY·source age약0.195초 상태에서도 목표속도와 FSM 갱신이약0.65초로 지연됐다. [D98 실패 기록](s4_d_active_source_slack_d98.md)을 보존한다. D는 미완료이며 E/F는 시작하지 않았다.

D99는 D 전용 관측 메모리에서 같은 도형의 경계·중심·면적을 다시 계산하는 비용을 줄인다. 소유 도형은 변경하지 않고 합집합 결과로 교체하므로 새 도형은 새 속성을 계산한다. 퇴출된 도형의 캐시도 제거해 보존 도형 수 이내로 제한한다. 원본 관측, 도형 합집합 순서, 확인2회, 미확인 관측의0.6초·새 clear3회, 차체 뒤 퇴출 조건, source 이력은 유지한다. 빈 관측이나 오래된 프레임을 새 자유 공간으로 처리하지 않는다.

경계는 같은 GEOS envelope의 좌표 극값을 직접 읽는다. [GEOS C API](https://libgeos.org/doxygen/geos__c_8h.html)의 `GEOSGeom_getXMin_r` 등 네 함수를 현재 스레드 문맥으로 호출한다. 기존 선형 도형의 bounds와 같으며 지원 함수가 없거나 실패하면 원래 bounds 연산으로 돌아간다. 중심·면적과 합집합은 원래 GEOS 연산을 유지한다. 다른 완료 패키지의 코드를 변경하거나 전역 연산을 대체하지 않는다.

`phase_d_cached_observation_properties` 기본값false는 기존 D 메모리를 유지한다. D99 프로필만 true를 선택한다. 활동 중 시작 여유0.40초는 유지하고, `planning_period_sec`로 지정하는 계산 뒤 대기 간격을0.1초에서0.02초로 줄인다. 같은 직렬 실행과 입력 drain·RPC 우선권을 유지하며 계산이 겹치지 않는다. 센서·Control의 주기를 변경하지 않는다. 모든0.5/0.6초 source·출력 신선도, 차체·충돌·경계·조향·횡가속도·후방·복귀 안전 기준도 유지한다.

종료된 D97 실패 원본298개 시각에서 전체 도형 WKB, 확인·퇴출 상태와 source 이력이 모두 같았다. 관측 메모리 계산 중앙값은39.279→32.917ms, 마지막80개 시각은44.489→37.171ms였다. 구성요소 비교이며 실제 Planning callback 전체 재현이나 주행 성공이 아니다. 관련120검사2.69초·2패키지 빌드1.31초·기존 센서/보정/native19파일 SHA 보존을 통과했다. 선정 전체 회귀와 실제 기동·정지90초·3배치 주행은 새 지문으로 검증한다.

결과는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d99_observation_properties_r1/`, 고정 실행 지문은 `0a778cf67ab119be4350ff23c237ed81876dae7890bf21876ecf8220db9c1f9d`다. `frozen-runtime-receipt.json`이 소스·프로필·Launch·세 native 바이너리·빌드 설정 및 묶음 SHA·복원 명령을 연결한다. 원본 비교는 `actual-failed-scene-memory-shadow.json`, 도구는 `tools/s4_d_observation_properties_shadow.py`다.

기존 스택의 주행 비활성·실제 정지·소유 종료와 제어0을 확인한 뒤 아래 개발 실험 명령을 사용한다. 완료 인증 명령이 아니다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d99_observation_properties_r1/runtime:$PYTHONPATH
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_cached_observations_d99.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2 \
  native_support_bounds:=true \
  native_ground_neighbors:=true
```

실제 파라미터와 runtime의 `observation_memory_backend=CachedObservationProperties`, `observation_bounds_backend=DIRECT_GEOS_COORDINATE_EXTREMA_V1`을 확인한다. 고정 센서 export SHA, 실제 브레이크 ACK·제어1개, 실제 소켓16MiB, 정지90초 최대0.35초/READY100%/새HOLD0을 통과해야 출발한다. 선정 회귀는 판정 XML뿐 아니라 실제 프로세스 exit0도 기동 조건으로 요구한다. 미해결 D 원본은 유지하며 D 전체 실제 검증 완료 후에만 데이터 정리·E→F→통합을 진행한다. push는 수행하지 않는다.

## 실제 검증 — 미완료

선정1041개171.49초·실제 검사 프로세스 exit0과 단일 D의 실제 코드/파라미터/메모리 backend·16MiB 소켓·제동 ACK가 통과했다. 정지90초는849쌍·최대0.148초·READY100%·새HOLD0이었다. 최초 감독 스크립트의 중복 인자는 실제 출발 전에 검출됐고 원본 스크립트·오류 로그를 보존한 뒤 관련 스크립트 전체를 컴파일했다. 알고리즘·프로필·스택은 그대로 두고 실제 비활성·정지·단일제어·90초 이후 새HOLD0을 확인해 감독만 재개했다.

실제 첫 배치는 NORMAL→AVOID_ENTRY 뒤4.66초에 source age0.605708초로 안전 정지했다. 독립 충돌·빈 경로·B2·C3·도로 포함 위반은0이지만 source HOLD1이므로 실패다. 원시 IMU/Localization 최대 간격0.098초·Ego0.108초였고, HOLD 직전에도 bag에는 새 결합 입력이0.15~0.20초 age로 도착했다. Planning이 사용한 source와 새 입력의 수신·반영 순서를 더 계측해야 한다. 메모리 캐시의 동일성과 비용 개선을 실제 주행 완료로 확대하지 않는다.

차량·장면 복원과 실제 정지·P단·브레이크를 확인하고 소유 스택을 종료해 제어0을 확인했다. [증거 SHA](validation/s4_d_d99_checkpoint_evidence.json)에 결과·원본 수신·정지 영수증을 연결한다. D 미완료, E/F 미착수다. 다음은 별도 D100 시각 진단으로 callback과 실제 출력 지점을 구분한다.
