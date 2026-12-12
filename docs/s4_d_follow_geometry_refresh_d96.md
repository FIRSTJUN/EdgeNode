# D96 유예 추종 중 준비 경로 갱신

D95의 실제 최고20.16km/h 시험은 추월 미진입으로 실패했다. 최초4.326초부터 소모된 준비 경로가 거절됐고 이후 예측 충돌과 복귀 공간 부족이 이어졌다. [D95 원본 분석](s4_d_new_account_d95.md)과 별도 D96 결과를 구분한다. D는 미완료이며 E/F는 시작하지 않았다.

변경은 D의 선택적 준비 경로 관리에 한정한다. `phase_d_refresh_prepared_geometry_during_follow` 기본값은false이고 읽기 전용이다. true를 명시한 경우, 안전 추종 때문에 실제 진입 계산이 유예된 동안에도 기존 준비 경로의 세대·tracker 세션·선행차ID·기하 유효성·남은 준비 거리2.5m를 확인한다. 소모되거나 다른 입력에 속한 준비 결과만 버리고 현재 자세에서 다시 준비한다. 작업 중인 계산은 취소하지 않으며 유효한 결과는 유지한다. 이 처리는 진입 허가를 부여하지 않는다. 이후 원래의 최신 source·차체·경계·지도·조향·횡가속도·후방·미래 충돌·복귀 공간 검사를 모두 통과해야 실제 진입한다.

`planning_follow_refresh_d96.yaml`만 갱신 옵션true와 기존 지원 범위의 준비 거리8m를 선택한다. D94의4m 프로필과 기존 기본 Launch는 유지한다. 예측 충돌 검사의20km/h 상한,0.5/0.6초 source 한도,0.4m 미래 여유,0.7m 평행 여유 및8m 복귀 간격을 변경하지 않는다. v61/A/B/C 완료 소스와 프로필도 변경하지 않는다.

수정 전 새 검사11개는7실패·4통과였다. 수정 후 해당 검사와 기존 관련 검사32개가 모두 통과했다. 두 패키지 빌드는1.38초에 성공했다. 센서·보정·기존 native19파일 SHA가 유지됐다. 고정 실행 지문은 `f816d4859d1d27adac9e092714988de2515e24c790d82e235789ed8d02943b27`이다. 선정 전체 회귀, 비활성 단일 기동·실제 소켓·actuator ACK·정지90초·동일 실제 배치 결과는 각 결과 파일로 추가한다. 미검증 결과를 통과로 간주하지 않는다.

결과는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d96_follow_geometry_refresh_r1/`에 저장한다. `frozen-runtime-receipt.json`이 고정 소스·프로필·Launch·빌드 설정·두 native 바이너리와 묶음 SHA 및 복원 명령을 연결한다. 기존 실행 스택을 정지·종료하고 제어 발행자0을 확인한 상태에서만 다음 명령을 사용한다. 아직 D 완료 인증 명령이 아니다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d96_follow_geometry_refresh_r1/runtime:$PYTHONPATH
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_follow_refresh_d96.yaml \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2 \
  native_support_bounds:=true
```

사용자의 현재 새 계정 센서 구성은 D95의 실제 native export와 고정 기준이 바이트 동일함을 확인했다. 이 검증을 센서 재설치로 대체하지 않는다. 미해결 D 원본은 유지하며 D 전체 실제 검증 완료 후에만 E→F→통합을 진행한다. Git push는 수행하지 않는다.

## 실제 검증 결과 — 실패 보존

고정 선정998검사171.17초가 통과했다. 실제 D96 파라미터·지문·11프로세스16MiB 소켓·브레이크 ACK·제어1개를 확인했고 정지90초는843쌍·최대0.141초·READY100%·새HOLD0으로 통과했다. 동일 A301 시작5m/NPC25m K5 10km/h 시험은 NORMAL→AVOID_ENTRY→AVOID_HOLD→RETURN·최고20.318492km/h를 기록했다. 그러나28.26초에 원래0.6초 source 한도를 넘겨 안전 정지했다. 완전 복귀·NORMAL 지속은 미완료이며 성공으로 판정하지 않는다. 독립 신원 감사는 통과했지만 전체 안전 감사는 source HOLD 때문에 실패했다.

최초 HOLD source age는0.600817초, Localization age는0.018801초였다. 원시 DDS/ROS IMU와 Localization 최대 source 간격0.084초, Ego0.095초로 원본 수신은 지속됐다. 후방 검출 원본 대비 지연은0.147→0.449초로 누적됐고, 해당 원본의 tracker 발행은 source age0.554418초였다. 이는 앞선9.589초 원시 IMU 공백과 다른 처리 계층 문제다. 실제 종료 원본을 재계산한 후방 검출은85~92ms, cProfile97ms 중70ms가 지면 연속성 판정이며64ms가 최근접점 검색이었다. 센서 주기·ROI·포인트·판정은 유지하고 이 계산의 동일 결과 최적화를 다음 단계로 검토한다.

종료 후 장면 복원, 실제 정지·P단·브레이크와 소유 스택 종료·제어 발행자0을 확인했다. 결과 원본과 수정 검증에 필요한 자료는 보호한다. [최종 JSON·감사·분석 SHA](validation/s4_d_d96_checkpoint_evidence.json)를 따른다.
