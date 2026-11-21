# D82 원본 동치 계산 최적화 — 개발·검증 중

D81 중간 보존 커밋 `da1d162`에서 계속한다. D는 미완료이며 E/F는 미착수다. 완료v61/A/B/C·고정센서·기존 기본Launch/전송프로필·지도와경로·0.5/0.6초source안전기준·0.35초운영기준·차체/경계/조향/횡가속도/복귀간격을 유지한다.

## D81 실패 원인 구분

D81 UDP-only8MiB는 실제11프로세스16MiB수신socket·ACK·정지90초를 통과했지만 실제주행약8.16초에Planning출력신선도 실패로 중단했다. 충돌·경계 등6종사건은0이고 장면복원·실제정지·비활성과실패원본보존을 확인했다. 추월·복귀 성공은 아니다.

종료bag의추가분석에서 마지막구간의deadline deferral이20→27회로증가했다. 마지막남은source여유는0.104356495초,예상검증비용은0.246286019초였다. 따라서출력0.6초공백전체를 단일callback0.6초실행으로설명하지 않는다. 원래시각을유지한채검증예산이부족해새path/speed발행을유예했고, 시험감시기는출력갱신실패로정지했다. `d82-d81-terminal-deadline-events-r1.json`에해당시각을보존했다.

실제active검증시간은약195–236ms였다. source→후방READY의p50/p95/max는235.95/350.62/386.90ms, source→완성추적은274.03/382.13/415.18ms였다. 후방ROI가새원본주기보다느려진구간의대기와추적결합지연이시간여유를소비했다. 정확한계층별시각은 `d82-d81-actual-pipeline-latencies-r2.json`을 따른다. r1은추적envelope가보존한원래main의published_ns를추적발행시각으로읽은분석이므로최종근거로쓰지않는다. r2는 `d_tracking_snapshot.published_ns`를사용했다. 두분석을삭제하지않는다.

## 선택한 변경

D전용 `throughput_roof.py`는기존exact-radius forest의수학을유지하며, native forest만사용할때필요없는SciPy KD-tree는실제조회가있을때생성한다. 지면seed는원래선택점의bounding box를원래반경만큼넓힌범위밖의점만검색대상에서제외한다. 모든가능한근접seed의순서·inclusive반경·전체선택점·원래plane fit을유지한다. 점·footprint·높이/ROI/센서값·차량모델·여유를줄이지않는다. 기존native반경binary와보정관련19개파일은동일하다.

전용worker `throughput_roof_node.py`와명시적 `perception_input_scheduling:=serialized_drain_fast_ground`에서만선택한다. main은기존D80serialized-main이며roof용backend가main프로세스로번지지않는다. 기본 `independent`와이전 `serialized_drain` 선택은유지한다.

실제D81원본PointCloud/IMU/world-pose24프레임(후방12·전방12,모두관측외곽존재)의전체cluster필드와ground진단이일치했다. profiler없이실행순서를교대하고각4회측정한합산중앙값은후방814.52→615.61ms(약24%감소),지붕전방154.04→120.78ms(약22%감소)다. 이는스택종료·압축부하정지상태의오프라인결과이며실제주행성공이나실행중개선율을대신하지않는다. `d82-lazy-bounded-ground-fair-benchmark-r1.json`과원본재생스크립트를따른다.

원본pending입력·보간한도·미완결승격금지·backend분리와새KD-tree/seed원본동치14집중검사·2패키지빌드를통과했다. 전체선정796검사(156.34초)도통과했다. 실제정지/주행검증은진행중이다. 아직주행성공프로필로승격하지않는다.

충돌검사앞bounding-box gate를추가한별도후보는21개기록입력의결과는동일했지만총계산중앙값255.23→452.65ms로느려채택하지않았다. 소스·검사·로그는 `d82_rejected_bounds_prototype/`, `d82-normal-actual-input-equivalence-and-timing-r1.json`, `d82-bounded-normal-tests-r1.*`에보존했다. 런타임에는포함하지않았다. 지면bbox만적용한첫후보와경로오류가난초기benchmark로그도별도로유지한다.

## 고정 실행·재현

결과루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 실행소스는 `d82_throughput_runtime_r1/`에읽기전용복사했다. 지문은 `bb185b175aa8126c5558f9228340a0448a05d378eff0c330681609308c986c2d`, manifest는 `d82-frozen-source-manifest-r1.json`, 원본보정/native일치는 `d82-preserved-calibration-native-files-r1.json`이다. 압축본 `d82-frozen-runtime-and-profiles-r1.tar.gz`와SHA/복원명령은 `d82-frozen-runtime-package-receipt-r1.json`에있다. 기존D80/D81묶음을덮어쓰지않는다.

아래는미완료버전의주행비활성재현이다. 기존스택의안전종료와제어발행자0개를확인한뒤에만기동한다. 실제소켓·파라미터·지문·센서·ACK·정지90초검증이모두통과하기전출발하지않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d82_throughput_runtime_r1:$PYTHONPATH
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground
```

기동순서는 `run-d82-udp8m-stationary-sequence-r1.py`와 `d82-udp8m-r1-stationary-sequence.json`을따른다. 기존소유D81스택은안전종료했다. 새단일스택은선정회귀통과를확인한뒤기동하고실제getsockopt·actuator ACK·정지90초를확인한다. 통과후에만같은실패배치를재시험하며, 하나라도실패하면출발/다음배치를진행하지않는다. D완료에는현재최종지문의3배치추월·복귀·NORMAL18km/h3초·기대추종·정적Lane/Offset/자연복귀·독립안전/원본/후방ID감사와완료커밋이모두필요하다.
