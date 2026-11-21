# D83 실제 수신 위치에 의한 Ego 변위 속도 — 미완료

D83은 D82 실제 정지의 구체적 입력 정합 문제를 수정한다. D는 미완료이고 E/F는 미착수다. 완료 v61/A/B/C·사용자 고정 센서·지도·경로·차체/경계/조향/횡가속도/복귀 간격과 source0.5/0.6초 및 current pose0.25초 안전 기준은 유지한다.

## 실제 원인과 수정

D82의 두 번째 정지90초는858source·최대0.245초·READY100%·새HOLD0으로 통과했다. 그러나 `d82_udp8m_fixed_start5_npc25_k5_pass20_r1` 실제 시도는 주행 활성화 후 약2.9초에 센서 HOLD했다. 실제 최고 속도는약0이고 NORMAL만 관측됐다. 실제정지·비활성·장면복원과 실패bag/ray/CDR의 완전 무손실 보존을 확인했다. 6종 중sensor HOLD가 있으므로 안전사건 모두0인 성공으로 세지 않는다.

종료bag의해당시각에는 원본GPS/IMU/Ego와전·후방LiDAR 및세ROI검출이계속새시각으로수신됐다. main/roof/rear는HOLD직전약0.10–0.23초source의READY였다. 반면완성추적프레임은약0.743초동안새발행이없었다. 추적기 원인은 `D_SOURCE_EGO_SPEED_UNPAIRED`였다. atomic status순서거부카운터는0으로,순서검사를삭제할문제가아니다. `d83-d82-actual-stop-window-r1.json`에모든원본source·수신시각·세ROI·추적상태를연결했다.

기존D상대속도보정은ROS Ego의현재source위치와정확히0.3초전보간위치의변위를사용한다. 원본Ego수신공백0.288초로현재위치가한번정합되지않았고,다음새프레임은현재위치가정합되어도0.3초전시각이그과거공백에걸려다시거부됐다. 이과거끝점문제가새완성추적발행을지연시켜원래0.6초source정지로이어졌다. 정지판단은올바르게작동했으며,불필요하게긴입력결합거부를수정한다.

명시적D83프로필은기존0.3초계산이가능하면원래결과를그대로사용한다. 현재source위치가원래0.25초보간기준으로유효하지만과거끝점만정합되지않으면,0.15–0.45초범위에서실제로수신한과거ROS위치끝점을선택해실제시간차로변위를나눈다. 현재위치외삽·Actor정답·보고된시뮬레이터속도단위·수신시각대체·source재기록은사용하지않는다. 실제끝점,current bracket,실제구간과기존가속도표준편차에의한구간차효과를기록한다. 절대장애물속도·공분산과실제Control속도를사용하는충돌/추월검사는변경하지않는다.

현재위치가정합되지않거나,이전실측이부족하거나,재배치로history가초기화됐거나,기존30m/s측정상한을넘으면계속거부한다. 기존독립추적오류를해제하지않는다. 원본재생에서문제가난16발행중현재위치가유효한9개만복구가능했고7개는계속거부했다. 예를들어source1795270903795000000은현재원본위치bracket0.092초가유효했고실제로수신한이전위치1795270903420000000과의0.375초변위로Ego0m/s를계산했다. 과거공백을통과하는가상위치는만들지않았다. 근거는 `d83-adaptive-ego-original-failure-replay-r1.json`이다.

## 선택과 보존

새모듈은 `adaptive_ego_velocity.py`,전용설정은 `config/s4_d/tracking_adaptive_velocity.yaml`이다. DLaunch에 `tracking_profile_file`을추가했으며기본값은기존 `tracking.yaml`이다. 기존0.3초프로필은덮어쓰지않는다. D83을선택하려면새파일을명시한다. D82의exactKD-tree/seed최적화는 `serialized_drain_fast_ground` 선택에서유지한다. 기존independent/serialized_drain·기본Launch동작도유지한다.

7개새입력계산검사와전체D집중152검사,2패키지빌드,선정803검사(172.34초)가통과했다. source/current interpolation·재배치·상한·기존오류유지·절대track/covariance불변을검사했다. 실제새프로필의정지/주행검증은진행중이며검사만으로완료하지않는다.

고정실행소스는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d83_adaptive_velocity_runtime_r1/`,지문은 `10f224f9dae6cfad2772ba900eb956d4612ebda36e3f7d0d7066bf664abad1c6`이다. source manifest·19개보정/native보존검사·전체소스/프로필아카이브와SHA/복원명령은각각 `d83-frozen-source-manifest-r1.json`, `d83-preserved-calibration-native-files-r1.json`, `d83-frozen-runtime-package-receipt-r1.json`을따른다. 결과루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다.

MORAI창활성화는선택한창에동일한EWMH활성화요청을보내는 `tools/morai_window_focus.py --activate`를사용한다. 두번요청해도활성상태를유지하는것을확인했다. 센서·렌더링·clock·network설정을변경하지않는다. 과거host CPU/포커스추적시도는결과JSON이생성되지않아원인증거로사용하지않는다. D82실제정지는위원본bag의구체적속도정합실패로판정한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d83_adaptive_velocity_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  tracking_profile_file:=/workspace/config/s4_d/tracking_adaptive_velocity.yaml
```

기존스택에중복기동하지않는다. 이전소유스택의비활성·정지·종료와Ctrl0확인후새단일스택을기동한다. 실제파라미터·지문·11프로세스getsockopt/동일inode진단16MiB·actuatorACK·정지90초기준을모두통과해야같은실패배치를시험한다. `run-d83-udp8m-stationary-sequence-r1.py`와각단계원본결과를따른다. D완료전에는3배치실제추월/복귀/정상속도회복·기대추종·정적Lane/Offset/자연복귀·독립6종안전/원본/후방ID감사·최종검증이남아있다. E/F는그후순서대로진행한다.

## D83 정지 및 실제 재시험 결과

D83 동일 소스의 정지90초 R1은845source·최대0.358초·READY100%·새HOLD0으로 엄격0.35초 기준 실패였다. 원본 IMU/Odometry0.263초 공백으로 해당 current interpolation이 거부된 근거를 `d83-r1-worst-gap-original-window.json`에 보존했다. 안전기준은 유지했다. 같은 스택 R2는848source·최대0.285초·READY100%·새HOLD0으로 통과했다. 실제11프로세스의 getsockopt 및 같은 inode 진단16777216바이트와 startup actuator ACK도 확인했다.

`d83_udp8m_fixed_start5_npc25_k5_pass20_r1`은 실제 주행 성공이 아니다. 활성 요청 및 정지 요청의 service ACK가 각각15초를 초과하여 관측기가 중단됐다. bag 구간은1795273096704192800–1795273129535953647ns이며736개 원본 Ego의 최고속도0.000030787km/h, FSM은READY였다. 그러나 launch 로그는 bag 종료 뒤1795273135.097초 NORMAL_DRIVE,3135.488초 READY를 기록했다. 따라서 ‘활성이 절대 적용되지 않았다’ 또는 ‘bag 종료 뒤 움직임이 없었다’고 판정하지 않는다. 이는 수신90초 성공과 별개의 운영/서비스 지연 실패로, 추월/복귀나6종안전 모두0 성공으로 세지 않는다. `d83-service-timeout-original-bag-window-r1.json`이 증거 범위를 명시한다.

별도 복구에서 소유 NPC만 제거했고 비활성 요청 ACK13.561초, 이후 실제속도 약0·가속0·브레이크0.65·DISABLED/READY·Ctrl1을 확인했다. `d83-service-timeout-safety-and-owned-cleanup-r2.json`에 기록했다. `d83-owned-stop-after-explicit-disabled-ack-r2.json`은 모든 소유 자식 종료와Ctrl0, `d83-ultimate-original-scene-parked-r1.json`은 사용자 궁극 원래 위치로0.00304m·yaw0.00020도 오차 내 복구 및P단·브레이크0.65·실제정지를 증명한다. 실패 summary를 성공/복구로 고쳐 쓰지 않았다. 다음 단일 스택에서 원래18WP 임무와 설정도 확인한 뒤 새 복구 영수증에 연결한다. ACK 지연의 callback/전송 원인을 조사하기 전 다시 출발하지 않는다.

사용자의 ‘검증 후 D 자료 압축 교체를 허용’ 승인에 따라 종료된D 임시 수신파일과 실패자료만 완전 원본 SHA·아카이브 해시·복원 바이트 검증·복원명령을 남겨 압축 교체한다. v61/A/B/C 및 성공한D의 원본 시험 증거는 대상에서 제외한다. `d83-authorized-closed-transport-r2/index.json`은 임시수신 보존 경과, `d83-released-only-verified-forensic-copy-r1.json`은 실패D82의 새로 복원한 중복본만 다시 원본 아카이브와 전량검증 후 해제한 기록이다.
