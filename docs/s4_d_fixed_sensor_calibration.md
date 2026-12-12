# D 현재 고정 센서 — 좌표 검증 및 실주행 재검증 진행

현재 D84는 미완료이며 E/F는 미착수다. D84는 센서/계획과 RPC의 상태 직렬 실행을 유지하면서 대기 RPC에 실행 기회를 보장하는 명시적 D 모드다. 같은 배치의 출발 없는 기록 부하 진단에서32개 RPC 모두 ACK(최대0.21356초)했고 장면·임무·정지를 복구했다. 같은 고정 지문의 정지90초는852source·최대0.283초·READY100%·새HOLD0으로 통과했다. 선정812검사·2패키지 빌드, 실제11프로세스16MiB socket·actuator ACK·비활성/Ctrl1을 확인했다. 현재 지문의 유효 실제 추월 배치는0이며 동일 실패 배치 재시험이 다음 단계다. 고정센서와 완료v61/A/B/C 및 원래 안전한도는 유지한다. [D84 수정·증거·실행 명령](s4_d_rpc_admission_d84.md), [SHA 증거 색인](validation/s4_d_d84_checkpoint_evidence.json)을 따른다. 아래 이전 기록은 당시 결과로 보존한다.


현재 D83은 미완료이며 E/F는 미착수다. D83 선정 803검사·집중 152검사·2패키지 빌드는 통과했다. 동일 코드의 정지90초 R1은 최대 source 간격0.358초로 실패했고 R2는848source·최대0.285초·READY100%·새HOLD0으로 통과했다. 실제 동일배치 재시험은 서비스ACK15초 초과로 중단됐고, bag 종료 뒤 지연된 활성/비활성 적용이 관측되어 유효 주행 성공으로 세지 않는다. 원본 bag 구간 최고속도는0.000031km/h였으며 종료 뒤 순간 동작은 완전 관측됐다고 주장하지 않는다. 시험NPC 제거, 비활성ACK, 실제정지·단일제어 확인 후 소유스택을 종료(Ctrl0)하고 사용자 원래장면으로 복구했다. 현재 P단·브레이크0.65, 주행 없음이다. 기존센서·완료v61/A/B/C·안전한도는 유지한다. [D83 원인·프로필·재현](s4_d_adaptive_ego_velocity_d83.md), [D82 정확 처리 최적화](s4_d_throughput_d82.md), [원본 증거 SHA](validation/s4_d_d83_checkpoint_evidence.json)를 따른다.


현재 D81은 미완료다. 같은D80고정코드(790선정검사·2패키지빌드)와D전용UDP-only8MiB로 실제11프로세스16MiB socket·actuator ACK·정지90초(855source/최대0.347초/READY100%/HOLD0)를 통과했다. 동일실패배치의 실제주행은 NORMAL→AVOID_ENTRY·최고21.11km/h 뒤약8.16초에Planning출력신선도 실패로 중단했다. 6종안전사건0·실제정지·비활성·장면복원·실패원본보존을 확인했다. 추월·복귀는미완료다. 현재소유스택을종료하고출력갱신지연을분석하며, 완료v61/A/B/C·고정센서·안전한도를보존한다. E/F는미착수다. [D81실제결과](s4_d_udp8m_d81.md), [D80입력순서수정](s4_d_input_scheduling_d80.md)을 현재근거로 삼으며 아래는이전시점의기록이다.

이 문서 아래의 D34/D29 및 각 버전 설명은 당시의 순차 기록이다. 최신 실행 상태는 위 요약과 `docs/validation/s4_d_fixed_sensor_progress.json`, 결과 루트의 `RESUME_STATE.json`을 함께 따른다. 끝의 기록에 모든 실패·수정·시험 근거를 보존한다.


사용자가 고정한 센서의 위치·회전·종류·개수·토픽·주기·연결을 변경하지 않는다. D29의 이전2.20m 장착 성공은 이전 배치의 기록이다. 현재 배치의 D/E/F 실주행 완료로 합산하지 않는다.

현재 보존 커밋은 미완료 D34 체크포인트 `72b93e059841c3b9d4d59fe9bac673f92919457a`이며 이전 `355b9323bfff3fb060863c5f27df8a14d9189f32`도 보존한다. 초기 좌표 검증에 사용한 D30 지문은 `279e7fcffb5e3e12ab7d8fd7236c45f3aac83db1a4f406ce036fd012450529d7`다. v61/A/B/C 소스·프로필·완료 증거는 유지했다. 새 결과는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`에 저장한다.

센서 원본은 [고정 스냅샷](../config/s4_d/user_fixed_sensors_20261120.json), SHA256 `d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5`다. 현재 호스트의 `SensorInfo_2020_Hyundai_Sonata.json`을 읽기 전용으로 복사했다. 기존4센서 설정은 이전 기준과 정확히 같다.

| 센서 | 저장 정밀 위치 XYZ(m) | RPY(°) | 토픽 | 설정 주기 |
| --- | --- | --- | --- | --- |
| 전방 VLP16 ID2 | 1.190,0,1.110 | 0,0,0 | `/lidar/points` | 0.1s |
| 후방 HDL64 ID5 | 0.431,0,1.078 | 0,0,0 | `/lidar_rear/points` | 0.1s |
| GPS ID1 | 0,0,1.010 | 0,0,0 | `/gps` | 0.2s |
| IMU ID3 | 0,0,0.980 | 0,0,0 | `/Imu` | 0.02s |
| 카메라 ID4 | 1.850,0,0.980 | 0,8.550,0 | `/camera/image/compressed` | 약0.0333s |

후방의 사용자 표시값0.43/1.08m를 저장 정밀값0.431/1.078m로 보정한다. 센서를 움직여 반올림값에 맞추지 않는다. 전방 메시지의 `/map` 헤더에도 실제 XYZ는 센서 로컬이다. 후방은 `d_roof_lidar`이며 실제 공통 표면으로 동일한 센서 로컬 해석을 검증했다.

D 전용 보정은 [고정 센서 로더](../ros2_ws/src/edgenode_dynamic_overtake/edgenode_dynamic_overtake/fixed_sensor_calibration.py), `rear_sensing.py`, [후방 Perception](../config/s4_d/perception_rear.yaml), [후방 worker](../config/s4_d/rear_sensing.yaml)에 있다. 원점x0.431m와 높이1.078m를 사용한다. 기존 Ego 기준 차체 높이대0.21~0.71m는 센서 기준−0.868~−0.368m로 변환한다. 지면 문턱−0.968m·관측 상한0.332m도 기존 Ego 기준0.11/1.41m를 보존한다. IMU는 source±0.05초 안에서 Z를 수평 보정하며, 검증된 기존 XY·yaw 지도 변환은 유지한다. 기존 신선도0.6초·차체·충돌·경계·도로·조향·횡가속도 검사를 유지한다. 고정 스냅샷이나 raw 프레임이 다르면 정지한다.

정지 원시12초 기록은 `stationary_original_scene/`에 있다. 전방110·후방88·GPS60개 고유 source 시각과 IMU429메시지/320고유 시각을 보존했다. 후방 최대 source 간격0.545초·수신 나이 최대0.0083초로 관측됐으며0.6초 한도를 늘리지 않았다. 설정 주기와 실제 수신 빈도를 혼동하지 않는다.

실제 source 광선의 정지 특성 분석에서는 좌우±3.8m의 가상 차로에 대해40m/60검사점 전부의 차체 높이대 지지를 관측했다.60m는 왼쪽86/90·오른쪽72/90으로 미증명이 남았다. 이것은 센서 특성 분석이며 도로 포함·차선 변경·주행 허가가 아니다.

Ego를 이동하거나 주행 활성화하지 않고 뒤쪽15m·28m에 정지 K7을 각각 배치했다. 두 센서의 실제 공통3D 표면을 동일 source의 IMU·위치로 세계 좌표에 대응했다. SDK는 배치·제거·사후 객체 선택에만 사용했다.

| 실제 정지 배치 | 전방/후방 고유 raw 프레임 | 공통 표면 잔차 p95 | 이전 D29 보정 계산상 p95 | Ego 위치 변화 |
| --- | --- | --- | --- | --- |
| 뒤15m | 100/97 | 0.05142m | 0.83530m | 0m |
| 뒤28m | 100/82 | 0.13212m | 1.00715m | 0m |

사전 선언한 공통 표면 p95 허용0.15m를 통과했다.28m 최대 최근접 거리는0.559m로, 서로 공통으로 보이지 않는 일부 점까지 모두0.15m 이내라는 뜻은 아니다. 실제 주행의 차량 간격·경계 안전 감사는 별도로 수행한다.

첫 최전방 점 비교 감사는1.711m 차이로 실패했고 파일을 보존했다. 전방 VLP16은 NPC의 높은 표면 일부(약0.943~0.951m Ego 기준), 후방 HDL64는 낮은 범퍼부터 높은 표면까지 관측했다. 서로 다른 표면의 최전방 점을 동일시한 검사 방법이 잘못되어, 실제 공통3D 표면의 좌표 비교로 교정했다. 점을 강제로 이동해 맞추지 않았다.

사후 근거는 각 `calibration_shared_npc_rear15/`, `calibration_shared_npc_rear28/`의 `summary.json`, raw bag, `shared-raw-3d-surface-audit-fixed-r1.json`이다. [기계 판독 정합 근거](../config/s4_d/fixed_sensor_alignment_evidence.json)에 원시 bag·요약·감사의 SHA와 변환 파일 지문을 연결했다. 이 근거는 좌표 검증이며 D 실주행 완료 증명이 아니다.

D29 복귀 직후20→5km/h 감속은 차선 밖 경계 표면이 차선 근거 없는 차량으로 추정되어 보존된 원인이었다. D30은 추정 중심에도 기존2.2m native 근접 기준을 적용한다. 모든 원시 조각은 정적 충돌 검사에 남긴다.3.8m 간격 차로 사이의 이동 차량 중심은1.9m로 계속 허용한다. 같은216개 기록 source의 재생에서 실제 NPC의 ID·위치·속도 결과는 동일했고, 근거 없는 추적 표본90→0·최대 전체 ID4→1로 줄었다. 실제 감속 해소는 새 배치 실주행으로 확인해야 한다.

현재 고정 배치의15km/h 예상 추종 시험 `d30_fixed_low15_expected_follow_20s/`는 약19.86초 NORMAL 추종을 통과했다. 실제 최소 추종 간격10.623m, 원본6종 안전 감사0건, 발행 추적 분석도 통과했다. 이것은 추월 완료 시험이 아니다. 새 D20 완료 조건은 복귀 후 실제·목표 속도18km/h 이상 NORMAL3초 지속이다.652개 이전 선정 회귀는 D29 결과이며 현재 버전 최종 회귀로 합산하지 않는다.

첫 고정 배치20km/h 시험 `d30_fixed_start5_npc30_pass20/`는 실패·정지·장면 복원됐다. Planning 발행 공백 최대0.298초, C 추적0.126초였고, 감시기에서 Ego·충돌 토픽만 약0.616초 미수신이었다. 같은 구간의 원본 bag에서 Ego 최대 수신 간격0.104초·충돌0.097초로 연속 수신돼, 그 중단을 Planning 콜백 정지나 MORAI 원본 메시지 단절로 판정하지 않는다. `d30-supervision-raw-source-gap-r1.json`에 source/receipt 시각을 보존했다. 후방 raw에는 별도로0.694초 source 공백이 존재하므로 후방 신선도 한도를 늘리지 않는다.

실패 입력의 기하 재생에서 현재 이동 NPC 원시 조각을 전체 미래 경로의 고정 물체로 검사해 `BODY_COLLISION`이 발생함을 확인했다. 충돌 문맥은 해당 NPC 원시 조각과 겹쳤고 정적 기억과는 겹치지 않았다. D31은 `motion_occupancy.py`에서 신선하고 실제 관측된 MOVING·차선 정렬 추적에 정확히 귀속되며 예측 차체가 해당 관측을 포함하는 조각만 시간별 불확실성 점유로 검사한다. 미관측·미확인·정지·새 장애물·다른 source 조각은 고정 점유를 유지한다. 현재 실제 Ego 차체에는 모든 원시 조각 검사를 계속 적용한다. 원래 정적 기억·Normal 제동·지도·조향·PP 제약을 유지하며, 시간 예측 여유에 추종 오차0.15m를 추가했다. 기하 작업자는 주행 허가를 발급하지 않으며 최신 부모 콜백의 모든 검사가 필요하다.

D31 집중검사36개와2패키지 빌드를 통과했다. 동일 실패 source의9.08초 시점에서 후보 생성이 가능해졌으나 실제 주행 성공으로 합산하지 않는다. D31 실제 동일 구간 재시험과 반복·정적 회귀가 진행 대상이다. 근거: `d30-entry-causes-actual-source-replay-r1.json`, `d31-entry-causes-actual-source-replay-r2.json`, `d31-motion-occupancy-tests-r2.xml`, `d31-build-r1.log`.

기동은 현재 스택과 중복하지 않는다. 정지·비활성·소유 프로세스 종료·제어 발행자0개를 확인한 뒤 사용한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml
```

15km/h 실험은 마지막 인수만 `planning_15.yaml`로 선택한다. 활성 MORAI 센서 구성은 로드·변경하지 않는다. `python3 tools/s4_d_sensor_profile.py`는 이제 읽기 전용 검사이며 파일을 설치하거나 센서를 로드하지 않는다.

정지 공통 관측과 감사의 재현 도구는 `tools/s4_d_stationary_sensor_calibration.py`, `tools/s4_d_shared_surface_audit.py`다. 실주행 도구 `tools/s4_d_trial.py`는 정합 근거·변환 파일 해시·고정 센서 SHA·후방 READY를 확인한 후에만 무장한다. 반복 실제 추월·정적 Lane/Offset/자연 복귀 회귀·최종 선정 회귀·증거 보존·독립 D 완료 커밋이 남아 있다. E/F는 착수하지 않았다.

D31의 동일 배치 실제 재시험은 약4.20초에 ENTRY로 진입했으나4.43초에 `D_LIVE_LATERAL_ACCELERATION` 정지했다. 시간별 교통 예측은 안전이었고, 당시 최대 기록 추종 오차는0.0107m 미만이었다. 성공으로 집계하지 않았다. 후속 D32는 기본 전환 길이를22m/4초에서26m/4.7초 기준으로 늘려 PP 응답 여유를 확보하고 추가 도로 길이와 후방 노출 시간도 함께 계산한다. 횡가속도 제한1.5m/s²를 유지한다. 집중검사36개와2패키지 빌드 통과 후 동일 start5/NPC30 배치에서 실제 재시험한다. 정지 시 예측 충돌 문맥도 D debug에 보존한다.

D32 실제 재시험은 ENTRY 후 계획 발행 공백으로 중단됐다. 실제 callback 약263~288ms 뒤 필요한 실행 예산 추정이0.309초로 늘어 신선한 입력을 기다리는 보류가 이어졌다. 감시 중단 후 `D_LIVE_LATERAL_ACCELERATION`도 기록됐다. 문맥은 요청20km/h·측정 곡률0.05064/m를 조합한1.56296m/s² 예측이며1.5 제한은 그대로 유지했다. `d32-first20-stop-window-r1.json`에 입력·계획·정지 시각을 연결했다.

D33은 기존 native convex hull·거리 계산과 제한된 기하 캐시를 D에서 사용하고, D 검증 PP의 같은 제어 창에 대한 입력 검증·길이 계산을 한번만 수행한다. PP의 투영·목표 보간·조향 산술은 완료 Control 소스와 같으며 실제 Control 노드는 변경하지 않는다. 무작위240개 곡선·창 교체와 비정상 입력에서 원본 결과를 비교했다. 검사38개·2패키지 빌드 통과. 동일 실패 입력의 프로파일링에서 전체 약222→174ms, PP77→54ms, 시간별 교통32→11ms였다. 프로파일러 측정이며 실주행 성능으로 대신하지 않는다. 정적 기억·현재 원시 충돌·경계·도로·조향·횡가속도·센서/Control0.6초는 유지한다.

D33은 실제19~20km/h로 ENTRY→HOLD까지 진행했으나11.225초에 시간별 불확실성 여유0.3953m가 요구0.4m보다 작아 정지했다. 완료로 집계하지 않는다. 계산 최적화 후 정상 발행이 이어졌고 동일 횡가속도 정지는 재발하지 않았다.

D34는 복귀 뒤 native handoff tail의 MGeo 꼭짓점에서만 계산되는4.347~5.263m/s² 점별 곡률과 실제 생성 전환 곡선의 약0.96~0.98m/s²를 구분한다. 전체 미래 차체·고정 장애물·지도 포함·B2/C3 검사는 모두 유지한다. 생성한 approach/entry/back C2 곡선 각각에는 기존 곡률·횡가속도 제한을 적용하고, native HOLD/tail은 완료 버전의 native-reference 계약과 동일하게 실제 PP 응답을 지속 검사한다. 넓은 후보가 잘못 탈락한 입력3.56초 재생에서0.5m 후보가 통과했다. 차선 내부 관측 변화에 대비한 추가 예약0.3m를 더해 병렬 진입 요구 여유는0.4→0.7m로 강화했다. 원시8점과 정규화 hull의 같은 실측 점유를 정확히 대응하며 공간 근사 매칭은 하지 않는다.

현재 D34 지문은 `d006e44e524150f9ee4f583f86b7d9bcc3cd262170d30c3e5393f051f683ec94`다. 집중검사38개·2패키지 빌드 통과, 실제 D34 반복 추월과 정적 회귀·최종 선정 회귀는 아직 미완료다. 이 변경은 **미완료 체크포인트**로 보존하며 D 완료 커밋을 대신하지 않는다. E/F는 착수하지 않는다.


2026-11-20 D35–D39 후속 상태: **새 고정 센서 배치의 반복 추월은 미완료**, E/F 미착수다. D35는 D34 정지의 원인을 rear-ray worker의 개별 BEST_EFFORT raw 구독 누락으로 확인했다. 같은 시각 다른 구독자는 원본 source를 받았다. 물리 센서와 DDS 발행 설정을 바꾸지 않고 D 전용 경량 raw 수신기에서 원본 CDR 전체를 보존하고 검증된 파일 참조를 내부에 전달한다. 수신기60초534원본 검증·최대 source 간격0.233초·오류0, 실제 full-archive 부하의 뒤15/28m 공통표면 p95는0.04990/0.14039m였다. `d35-light-rear-ingress-passive-r1.json`, `calibration_d35_shared_npc_rear15/`, `calibration_d35_shared_npc_rear28/`에 원시 근거가 있다.

D37은 같은 고정 HDL64의 전방 관측도 D 내부에서 해석한다. 센서를 추가하거나 이동하지 않았다. 기존 전방과20ms 이내의 atomic source를 짝짓고, 실제 겹침과 승용차 전체 크기 조건을 만족하는 원시 조각만 결합한다. 원본 C 추적기와 원래 주행 소스는 수정하지 않았다. 앞15m 공통3D 표면 p95 0.064995m를 통과했다. 앞20m의0.211912m와 앞28m의0.269255m는0.15m 점별 지표를 통과하지 못했으며 원인을 확정하지 않았다. 실패를 숨기거나 허용치를 바꾸지 않았다. 현재 [D37 정합 근거](../config/s4_d/fixed_sensor_alignment_evidence_d37.json)는 변경 없는 D35 뒤15/28m와 D37 앞15m로 입증한 강체 외부 좌표 변환만 인증한다. 모든 거리의 점별 정밀도나 주행 성공 인증이 아니다.

D36의 부분 관측 구간 평균 이동 필터는 오프라인 보존 후 D37에서 실제 시험했으나 NPC 종속도 편향을 만들었다. D38은 부분 관측 구간 안에서 이미 유효한 평균을 이동시키지 않는 방식으로 복원하고 실제 관측 축의 과거 변위 증거만 보탰다. 동일346개 source 재생에서 위치 p95 0.8275→0.2185m, 성숙 추적 위치 p95 0.8254→0.15203m로 개선됐으나 이는 오프라인 결과다. `d38-paired-source-filter-replay-r1.json`에 두 버전을 같은 원시 입력으로 비교했다.

D35·D37 실제 start5/NPC30 시험은 NORMAL 추종 후 미완료였다. D35 원본 summary의 복원 값은 누락됐으며 이를 고치지 않았다. 별도 `d35-failed-trial-restoration-receipt-r1.json`에서 실제 정지·원래 Ego/미션·NPC 제거 복원을 확인했다. D37·D38은 도구의 정상 종료 과정에서 복원됐다. D38은 약4초에 실제 ENTRY에 진입했으나 약5초에 `D_LIVE_LATERAL_ACCELERATION` 정지했다. 실제20.6395km/h, 예측 곡률0.050040/m·횡가속도1.64480m/s²가1.5m/s² 한도를 넘었다. 실제 기록 최대 추종 오차는0.04593m 이하였다. 안전 정지를 성공으로 세지 않는다.

D39는 D 전용 `guarded_control.py`와 `command_envelope.py`를 추가했다. 동적 추월에서만 max(실제 속도, 목표 속도,20)+1km/h를 기준으로1.35m/s² 조향 명령 한도를 계산한다. 검증 PP와 실제 제어 명령에 같은 제한을 사용한다. 원래1.5m/s² 실제·예측 안전 검사, 조향 변화율, 지연, 차체·B2/C3·도로 포함·추적오차·센서0.6초와 제어 watchdog은 유지한다. NORMAL과 정적 Lane/Offset에서는 완료 Control 코드를 그대로 호출한다. 기존 제어 소스와 v61/A/B/C 프로필은 변경하지 않았다. D39 지문은 `471a8e38a5647381f3a53ef1406dbb251fc8767f9ab52600ab3abf00512640a1`, 집중검사45개·2패키지 빌드 통과. 현재 같은 배치 실제 재시험 대상이며 완료 판정이 아니다.

종료된 실패 bag의 무손실 압축은 `tools/s4_closed_bag_preservation.py`로 수행한다. 원본 전체 SHA/크기와 완전 압축 해제 결과가 일치한 뒤 중복 원본 표현만 교환한다. 원시 메시지는 제거하지 않는다. 각 시험의 `lossless-bag-preservation.json`에 해시·복원 명령이 있다. 압축 bag을 복원하지 않은 채 감사하면 명시적 오류로 중단하며 빈 입력을 통과로 오판하지 않는다. 완료된 v61/A/B/C 보존 묶음은 압축 대상에 포함하지 않는다.


D39 동일 배치 실제 재시험은 ENTRY 후 약5.48초에 감시기가 계획 토픽0.64초 미수신으로 중단했다. 원본 bag의 `d39-stop-timeline-r1.json`에서 실제 활성 callback 한 차례274ms(노드 측 기록 비용 약320ms) 후 예산0.3401초를2초간 유지해, 남은 입력 시간0.24~0.33초에서 연속 보류됨을 확인했다. 이후 정지 중 `D_LIVE_TRACKING_ERROR`도 기록됐다. 이를 성공 또는 센서 물리 단절로 분류하지 않는다. D40은 같은 최근2초/8회 비용의 최대값 대신 중앙값+20ms로 실행 순서를 추정한다. 반복 지연은 여전히 예산을 증가시키고 최종 source-time·물리·제어 watchdog 검사를 그대로 통과해야 발행된다. 특정 시점의 비용 이상치가 다음 신선한 입력의 실행을 막지 않도록 한 변경이다. 집중검사46개·2패키지 빌드 통과 후 실제 재시험한다.

D40 선정 회귀검사667개(기존621+D46)와2패키지 빌드를 통과했다. `d40-selected-regression-r1.xml`·실제 argv JSON·로그를 보존했다. D39 원본6종 안전 감사는 모두0건이고 원본 CDR134개·판단 가능 source52개 무결성 검사를 통과했지만, 계획 발행 공백으로 중단된 실패는 그대로 유지한다. 현재 D40 실제 동일 배치 재시험을 진행하며 이 상태는 완료가 아닌 중간 보존 대상이다.


D40 실제 재시험은 약5.13초에 `D_LIVE_TRACKING_ERROR` 정지했다. 기록된 실제 최대 오차0.11554m와2초 미래0.15m 초과 판단을 구분한다. 원본6종 감사0건, CDR135개·판단 가능52source 보존 통과, 장면 복원 완료. D41은 비동기 계산 중 소비되는 접근 거리와 측정 조향 응답 지연을 반영했다. 직진 접근4→8m, 진입 시 남은 접근2.5m 이상, D 프로필 actuator delay0.1→0.3초로 보수화했다. 같은 구간에서 약4.14초 ENTRY 후11.18초까지 진행했지만 다시 예측 추종오차로 정지했다. 실제 최대 오차0.12706m, 장면 복원 완료이며 성공으로 집계하지 않는다.

D42는 D 동적 추월만 측정 곡률로0.3초 뒤 응답 자세를 예측해 PP 목표를 계산한다. 완료된 Control의 기존 `compute_compensated` 계산을 재사용하며 원래 Control 소스는 수정하지 않는다. D의 동적 예측 모델도 같은 보상을 사용하고, 원본2초 rollout의 명령 부호·slew·지연·실제 곡률·1.5m/s²·0.15m·전 차체/경계 검사를 유지한다. 모델의 추종오차 실패 문맥도 기록한다. 정적 및 NORMAL은 보존한 원래 계산을 사용한다. 지연 보상과 명령 제한 상수는 읽기 전용 파라미터로 검증한다. 집중49검사·2패키지 빌드 통과. D42 지문 `8ef8d5318839b8989e3cc8f794e94c83e2f132316e19639aef69ca02afdb8f95`; 실제 같은 구간 재시험 중이다.667개 선정 회귀는 D40 지문의 통과 기록이며 D42 최종 회귀로 대신하지 않는다.


D42는 실제45초 NORMAL 추종만 진행하고 시간 종료됐으며 추월 성공은 아니다. 원본6종 감사0건, CDR453개·판단 가능347source 보존 통과. 발행 추적의 위치 p95 0.202m·절대 속도 p95 0.333m/s·ID/차선/이동 분류100%였지만 상대속도 p95 1.0967m/s로1.0m/s 기준을 초과했다. D43의 원시 Ego 물리 속도 source 보간만으로는 같은 기록의 상대속도 실패가 해결되지 않았다. 실패·오프라인 재생을 숨기거나 감사 기준을 낮추지 않았다.

D43은 실제 약20km/h로 ENTRY 약5.07초→HOLD 약11.81초까지 진행했다. 약16초에 고정 HDL64 결합 source가0.6초를 넘어 목표0과 안전 제동을 발행했고, 정지 중 추적ID가 만료된 뒤21.20초에 `D_LEAD_TRACK_UNAVAILABLE`로 끝났다. 뒤쪽 시야 단절이라는 초기 가설은 확정하지 않았다. 기존 전방 ROI도−60m이며, 첫 사건은 결합 source 신선도 실패였다. `d43-source-pair-stall-diagnostics-r1.json`에 HDL64 처리 최대427ms·주 전방125ms·원본 raw 수신 연속을 연결했다. CDR245개·판단 가능176source 보존 감사 통과, 실제 장면 복원 완료.

D44는 D roof 프로세스에서만 완성 Perception 검출 함수의 반경 그래프 표현을 바꾼다. 모든3D 원시 점·거리·필터·지면·군집·좌표 변환·타일 경계를 유지한다. 반경/2 격자의 각 셀 내부는 실제 반경 안에서 연결되며, 이웃 셀을 잇는 실제 거리 간선을 하나씩 보존해 동일 연결 성분의 spanning forest를 만든다. 전체 조밀 그래프의 수백만 간선을 저장할 필요가 없다. 별도 D CPython 확장 `_radius_native.cpp`에 있고 원래 Perception 소스와 native 확장은 변경하지 않는다. D의 격리된 함수 namespace에서만 사용하며 일반 Launch는 이 함수를 불러오지 않는다.

실제 실패 구간 HDL64 원본20프레임의 완전 검출 dataclass(모든 점 수·중심·클리핑/타일 경계)가 기존과 정확히 같았다. 오프라인 원본 p50/p95 180.8/333.6ms→새35.3/42.6ms였으며 실주행 성능으로 대신하지 않는다. `d44-dense-raw-detector-equivalence-r1.json`에 CDR·IMU source와 바이너리 지문을 보존했다. [D44 좌표 검증 연결](../config/s4_d/fixed_sensor_alignment_evidence_d44.json)은 변경 없는 D37 강체 변환과 이 실제 원시 프레임 동등성만 인증한다. 앞20/28m 점별 실패는 그대로 남는다.

상대속도는 D44에서 NPC 위치 상태와 같은 source 시간 기준으로 Ego의 최근0.3초 Localization 위치 변위를 계산해 뺀다. 물리 속도 보고값과 source 좌표 미분을 섞지 않는다. 원래 Ego 자세·NPC 절대 상태·공분산·source stamp/age는 유지하고 보간·과거 관측이 부족하면 READY를 주지 않는다. Actor 정답은 계속 사후 감사에만 쓴다. D44 지문 `fe5a1b87b60c6cfb55ae346669219577386b58352bc1f8f203be4b3360132dbf`, 집중검사54개·2패키지 빌드 통과, 실제 동일 구간 재시험 중이며 D 완료는 아니다.

D의 C++ 확장은 다음 빌드로 생성한다. native `.so`는 Git에 넣지 않고 실제 시험의 소스/바이너리 보존 tar 및 D 지문으로 묶는다. Python·CPP 소스와 바이너리 각각을 지문에 포함한다.

```bash
cd /workspace/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select edgenode_dynamic_overtake edgenode_bringup
source /workspace/ros2_ws/install/setup.bash
```

D35의 원본 summary는 복원 항목이 누락된 실패로 유지한다. 별도 복원 영수증의 실제 정지·제어 발행자·원래 Ego 자세/차량 목록을 검사하고 그 영수증 SHA를 연결한 뒤 폐쇄 bag을 완전 SHA 왕복 검증해 압축했다. 원본 실패 summary를 성공/복원으로 바꾸지 않았다. 복원 근거와 압축 영수증은 각각 별도 파일이다.


D44는 같은 배치에서 ENTRY4.08초→HOLD11.35초→RETURN19.78초까지 실제 진행했으나21.87초 계획 발행 신선도 감시로 중단됐다. 후속 기록의 `D_AUXILIARY_REAR_SENSOR_STALE`와 `d44-return-auxiliary-source-stall-r1.json`을 연결했다. 전방 roof 최적화와 별개로 원래 후방 Perception 프로세스의 처리/수신 지연이 남았다. 원본 CDR245개·판단 가능165source 보존 감사는 통과했고 장면을 복원했다. 복귀 완료·NORMAL 지속 성공으로 세지 않는다.

D45는 명시적 D Launch의 후방 Perception도 같은 D 고정 roof 어댑터로 기동한다. 앞/뒤의 기존 YAML ROI·물리 센서·좌표·높이·모든 입력 점은 유지하며, 경량 원본 CDR 전달과 동일 반경 forest를 두 역할에 사용한다. 각 실제 노드의 읽기 전용 `d_radius_component_backend=EXACT_RADIUS_FOREST_V1`를 검증하고 역할별 detector_runtime에 코드·native 바이너리 지문을 발행한다. 후방 진단 토픽도 bag에 추가했다. 원래 Perception/Control 소스나 기본 Launch를 수정하지 않는다.

실제 D44 복귀 구간의 후방 원본20프레임도 모든 군집 dataclass가 기존과 정확히 같았다. 오프라인 p50/p95 112.2/146.1ms→80.3/100.2ms, 근거 `d45-dense-rear-raw-detector-equivalence-r3.json`. 초기 r1/r2는 오프라인 PoseHistory가 장면 복원으로 지워져 충분한 주행 프레임을 평가하지 못해 실패했으며 기록을 남겼다. r3는 감독 정지까지의 실제 주행 구간만 읽고 원시 Ego/IMU와 짝지었다. [D45 좌표/검출 연결](../config/s4_d/fixed_sensor_alignment_evidence_d45.json)은 앞20·뒤20 원시 동등성과 변경 없는 강체 변환을 연결하며 실주행 완료 인증은 아니다.

현재 D45 지문 `98b47ed73ecced972f4e3cf7a7b0a13044baa4a872c11c23f061959f98eced5d`, 집중검사54개·2패키지 빌드 통과. 동일 실제 배치를 준비 중이며 D 반복 추월·정적 실주행 회귀·최종 선정 회귀·완료 커밋이 남았다. 이 시점은 **미완료 체크포인트**, E/F 미착수다.


D45 실제 시험은 NORMAL 추종 후 미완료였다. 진입 구간 후방 미증명과 이후 `BODY_COLLISION` 후보 탈락을 보존했다. D48 오프라인 source 대조35개 중 기존 서로 다른 시각의 입력19개에서 이동 조각 귀속이 없었고, 같은 source의 원시/추적을 사용하면35개 전부 귀속됐다. 이것은 원인 진단이며 새 주행 성공 증거가 아니다.

D46부터 D의 `paired_scene.py`가 원래 전방 atomic 프레임과 해당 source 추적을 묶는다. Planning이 원래 status·points·digest·시각을 그대로 C guard로 검증한 뒤 같은 source의 추적을 사용한다. 다른 source/코드 지문은 거부하고 unknown 원시 조각은 계속 고정 충돌 점유다. 같은 데이터를 재전달해도 원래 receipt/source/producer 신선도는 갱신되지 않는다. D46 첫 시험은 실제 출발 전 속도0·목표0·제동0.8·센서READY의 `WAIT_FRESH_VALIDATION`으로 중단됐다. D47부터 명시적 시험 인수 `--stationary-startup-validation-seconds 3`에서만 최대3초의 이 정지 검증을 별도 표기하고 모든 원본 샘플·시각·감사 구간을 유지한다. 최초 움직임/양의 명령 이후, 센서 fault·latched reason·BLOCKED·충돌·BRAKING_DISTANCE·실제 주행 정지는 예외 없이 실패다. 일반 기본값은0이다. 실제 source 큐도 D 내부 원본 참조 KEEP_LAST5→1로 줄였고 물리 센서 주기/연결은 변경하지 않았다.

D47의 전달 계층은 최신 원래 오류 상태 뒤에 과거 추적 묶음의 원래 상태 번호를 재발행해 `SENSOR_STATUS_REPLAY`를 발생시켰다. 출발 예외에서 이 오류를 허용하지 않았고 실패/복원했다. D48은 원래 producer 번호를 고쳐 쓰지 않고 오래되거나 중복된 atomic 상태만 보류한다. 최신 번호에 잘못된 source 시각이 오면 기존 C 검사로 그대로 전달해 검출한다. 출발 전 latched fault/blocked도 명시적으로 검사한다. D48은 주행 전 `/planning_node/get_parameters` 응답15초 초과로 실패·복원됐다. 당시 Planning CPU 약100%, source 수신과 센서READY는 유지됐다. 원시 후방 장면 반복 디코딩 측정은 약9~12ms였다.

D49는 큰 전체 추적의 중복 구독을 없애고 `/dynamic_overtake/tracking_health`의 작은 상태로 오류/신선도를 전달한다. 전체 관측/추적은 같은 source atomic 묶음으로 유지한다. 상태 메시지로 이전 묶음을 복원할 때 source·tracker session·원래 장애물 digest가 모두 일치해야 하며 원래 시각은 변경하지 않는다. 모든 source/충돌/차체/경계/조향/횡가속도/제어 watchdog 제한을 유지한다. 지문 `3243bdbd5da48847b73d23623aac821deaac65554d4ce7404ee50b5314bd73d9`, 집중검사61개(D59+출발 분류2)·2패키지 빌드 통과. 새 배치의 완결 추월은 아직0개이며 동일 실제 배치를 준비한다. D/E/F는 완료가 아니다.

종료된 D 프로토타입 성공 bag도 `--include-closed-d-success`를 명시하면 전체 원본 SHA 왕복 일치 후 압축 보존할 수 있다. 이때 원래 summary success/verification을 영수증에 유지하고 원래 판정·코드·해석을 변경하지 않는다. v61/A/B/C 완료 결과 루트는 이 도구의 허용 범위 밖이다. 기존 D27·D28 low15의 종료 bag을 이 방식으로 보존했고 이전 장착/기준의 성공으로만 취급한다. 원본 SQLite가 필요한 감사는 영수증 명령으로 새 디렉터리에 완전 복원해야 한다.


D49는 실제 ENTRY→HOLD 이후 약13.50초 계획 발행 신선도 감시로 중단됐고 장면을 복원했다. 완료로 집계하지 않는다. 실측 검증 비용168~213ms 중 NORMAL 안전 검사68~88ms, PP 예측57~77ms가 주요 부분이었다. thread CPU 관측상 계산 작업자가 주로 CPU를 사용했으므로 executor busy-loop라는 초기 가설은 확정하지 않고 executor 변경을 적용하지 않았다.

D50은 별도 D 모듈 `vector_pp.py`에서 NumPy로 가까운 segment 후보를 찾되 최종 거리·projection·조향 값을 원래 scalar 식으로 다시 계산한다. 곡률의 전체 heading variation이 예산보다 작은 경우에만 기존 상수 lookahead 결과를 재사용하며 나머지는 원래 함수를 호출한다. `cached_normal.py`는 변경하지 않은 NORMAL safety 함수의 격리된 namespace에 동일 좌표의 원래 GEOS 도형/버퍼와 swept body 캐시를 제공한다. source·차체·경계·제동·조향·횡가속도 기준은 유지한다. 실행 코드 manifest는 첫 로드 때 고정하고 변경 전 전체 노드 종료·재빌드·재기동 순서를 지킨다. 완료된 v61/A/B/C 소스는 변경하지 않는다.

D50 지문 `d9e7c5bcf5d99b80c10eba9fcca2664c4c8b871dbd2c3eb00bbba97c7915f6cd`. 집중64검사·2패키지 빌드 통과. 오프라인 정확 비교에서 PP100회 중앙값18.45→3.21ms,219개 segment의 도형/버퍼27.53→1.06ms였으며 실제 주행 성능을 대신하지 않는다. 근거는 결과 루트의 `d50-exact-math-tests-r2.xml`, `d50-build-r1.log`, `d50-exact-math-benchmark-r1.json`이다. 변경 없는 D47 좌표 검증 의존 SHA 전부 일치를 재확인했다. 주행 비활성 센서READY·단일 제어 발행자·실속도 약0과 파라미터 응답4.6ms를 `d50-passive-source-state-r1.json`에 보존한 뒤 동일 MORAI 배치 재시험을 시작했다. 아직 D 성공을 주장하지 않으며 E/F 미착수다.


D50 첫 시험은 출발 직전0.12초의 원래 세 자세 interlock을 관측기가 잘못 거부했다. bag에서 `VALIDATING/WAIT_FRESH_VALIDATION`, blocked=true·빈 경로·목표0·브레이크0.8·실제 속도0·센서READY를 확인했다. 이전 분류기는 blocked=false와 유효 경로를 함께 요구하여 이 정확한 생산 상태를 허용할 수 없었다. `tools/s4_d_startup_validation.py`는 명시한3초 grace에서, 어떤 양의 목표/가속 또는 실속도0.15km/h 초과가 한 번이라도 관측되기 전의 이 정확한 상태만 따로 분류한다. BLOCKED·다른 사유·active·센서 fault·실제 출발 후 정지는 허용하지 않는다. 차량 알고리즘/기준은 그대로다. 새 집중65검사를 통과했다. 관측 inbox를 갱신한 경우 실제 판정 snapshot도 원본 row에 추가해 사후 감사가 처음 snapshot과 나중 판정을 혼동하지 않게 한다. 첫 실패 및 복원은 그대로 보존하고 같은 D50 소스의 r2 실제 배치를 준비한다.

저장 공간 확보를 위해 닫힌 정지 좌표 검증 bag도 `--include-closed-d-calibration` 명시 인수와 실제 정지·미이동·원래 inventory 복원 기록을 검사한 뒤 전체 SHA/크기 왕복 검증으로 압축 보존한다. 원래 summary/실패 지표/증거 SHA는 바꾸지 않으며 원본 bytes는 새 폴더로 복원할 수 있다. v61/A/B/C 완료 묶음은 허용 범위에서 계속 제외한다.


D50r2는 출발 interlock 분류 후 NORMAL 추종만 수행했다. 약34.63초 source stale로 실제 안전 정지하여 실패·복원했다. 원본 CDR 감사 통과, 발행 추적 감사 통과. 원본6종 감사에서 충돌·경계·미증명은 별도 JSON을 따르며 source HOLD 사건이 있으므로 성공으로 세지 않는다. 광선 전달 감사는 실제 승인 source가0개여서 success=false이며, CDR265개 판단 가능 source 보존 통과와 구분한다. `d50r2_fixed_start5_npc30_pass20`의 모든 실패 자료를 보존한다.

D51은 `rear_history.py`에서 신선도0.6초 안의 실제 광선만 유지하고, 각 물리 센서별로 추적 source에 가장 가까운 한 프레임을 선택한다. 기존 최대0.2초 pairing을 그대로 유지하고 tracker session이 바뀌면 이력을 폐기한다. 같은 source를 재전달해도 나이가 갱신되지 않는다. 후방 빈 공간을 추정하지 않으며 현재 auxiliary 감지의 READY·fault·신선도 검사도 유지한다. 센서 변환/설치와 D47 인증 의존 SHA는 변경하지 않았다. 지문 `083aeb80db10c9b96c30300084fda45a02913bde8fa1245cd323e2b49b135979`, 집중66검사·2패키지 빌드 통과. r1 검사 실패는 초기화 없는 테스트 fixture의 history 누락이었으며 fixture만 생산 초기화에 맞춰 수정한 r2 통과를 연결한다. 실제 같은 배치를 다시 준비하며 완료를 주장하지 않는다.

닫힌 D 전송 임시 ring은 `tools/s4_d_closed_transport_preservation.py`가 전체 노드 종료와 각 파일의 전체 압축 복원 SHA/크기 일치를 확인한 후 별도 `closed-transport-preservation` 보존 묶음으로 옮긴다. 시험 증거 원본 폴더는 바꾸지 않는다. 과거 종료한 S4 실험 bag도 명시적 `--include-closed-legacy-s4`로 허용된 과거 실험 루트에서만 동일 byte proof로 압축한다. 완료 v61/A/B/C 루트는 계속 제외한다. 기존 summary/판정/지도/코드/증거 hash를 변경하지 않는다.


D51 실제 동일 배치는 ENTRY3.75초→HOLD11.07초까지 약20km/h로 진행했고16.78초 `D_LIVE_D_PREDICTED_TRAFFIC_CONFLICT`로 중단·복원했다. 원인은 원래 lead ID1이 아닌 새 UNKNOWN ID2의0초 예측 여유0.102m였다. ID2의 실제 LiDAR 표면은 같은 NPC 앞부분이고, Ego 차축 위치와 고정 LiDAR 원점 사이0.431~1.190m 차이를 무시한 표면 방향 확정이 별도 앞뒤 중심을 만들었다. 실제 충돌·금지B2·물리C3·도로 포함 미증명·센서HOLD0, 실패 전환의 unexpected empty1은 그대로 기록한다. 추적 감사 통과와 추월 실패를 구분한다. 원본 `live-timed-conflict-window-r1.json`, bag, CDR/광선 감사와 source tar를 보존했다.

D52의 D 전용 `vehicle_observation.py`는 현재 두 LiDAR의 실제 고정 원점을 사용한다. 두 원점이 모두 같은 visible face를 증명할 때만 해당 축을 점 관측으로 확정하고, 센서들이 면을 가로지르는 시점에는 원시 점을 모두 포함하는 위치 구간을 유지한다. 모든 원시 점이 하나의 승용차 prior 안에 들어가는 유일한 기존 후보만 부분면 해석을 보조한다. 둘 이상의 후보가 가능하면 신원을 선택하지 않는다. 기존 KF·원시 차체 충돌·미확인 점유·공분산·신선도·추월 간격 기준은 그대로다. 후방 history의 서로 다른 callback group 접근도 lock으로 보호한다.

실패 D51의 동일 원본128 source 오프라인 재생에서 최대 전체 ID2→1, 위치 p95 0.447→0.450m·속도 p95 0.943m/s(동일)였다. 근거 `d52-d51-fixed-origin-tracking-replay-r1.json`은 Actor를 사후 오류 측정에만 사용하며 실제 D 완료 증거가 아니다. 집중67검사와2패키지 빌드 통과. D52 지문 `0f4c3196607ff79cd66e3619698ad70cac4797286e700cc23ec9fa8254b753b0`, 고정 센서/변환 의존 SHA 불변을 확인했다. 같은 실제 MORAI 배치를 다시 준비하며 D/E/F는 계속 미완료다.


D52 첫 실제 시도는 양의 출발 요청 RPC가3.8초 뒤 응답해 원래3초 출발 관측 범위를 넘었고, 아직 실속도0·목표0의 interlock을 관측기가 실패 처리했다. 주행 성공으로 세지 않고 원본 실패/복원을 보존했다. D52r2는 실행 노드를 그대로 사용하며 observer만 보완한다. 명시적3초 준비 분류는 출발 RPC 응답부터 계산하지만 원래 drive_started 시각·bag·전체 elapsed 시각은 유지한다. 대기 중 수신한 양의 목표/가속·실제 움직임은 sticky 기록하여 이후 정지 snapshot으로 사라질 수 없게 한다. 한 번이라도 관측되면 출발 전 예외는 더 이상 허용하지 않는다. 집중68검사 통과, 차량 실행 소스/지문은 D52와 동일하다.


D52r2는 움직이는 lead ID1을 유지한 채 ENTRY/HOLD까지 진행했지만18.27초 `SENSOR_SOURCE_STALE`로 정지·복원했다. 실제 수신 bag의 원본 전방 source age 최대0.228초·roof0.347초와 별개로, 서로 독립적으로 프레임을 선택한 두 검출기의 공통 source 전달 공백이0.37~0.42초였다. 원래0.6초 검사에서 당시 마지막 결합 source age0.626초를 검출한 정상 안전 정지이며 성공으로 세지 않는다. `source-deadline-window-r1.json`과 `possible-source-pair-gap-diagnostic-r1.json`에 연결했다. 입력 짝 허용20→50ms의 오프라인 비교는 모두132쌍·최대 공백0.412초로 동일하여 허용 범위를 바꾸지 않았다. 전방 VLP16 원본20프레임의 exact forest 비교도 완전 동일했지만 p50 44.23→44.78ms로 유의한 이득이 없어 원래 전방 검출 계산을 유지한다.

D53은 D Launch에서만 전방 VLP16과 기존 roof의 전방 해석을 같은 실제 원시 epoch로 조정한다. `cloud_coordinator.py`/`paired_clouds.py`가 원본 CDR bytes와 source stamp를 그대로 전달하고, 두 실제 detector READY가 해당 source에 도착하면 다음 최신 짝을 전달한다. 원래20ms pairing을 유지하고 dispatch source age를0.15초 이하로 제한한다. 검출이0.35초 지연되면 준비 작업을 새 실제 source로 재시도하되 READY나 센서 상태를 만들어내지 않는다. 원래0.6초 안전 감시는 그대로다.

`main_perception.py`는 완료 Perception의 원래 검출·변환·필터·점 전체·진단·지면 검사를 호출하며 원시 입력 전달만 D source로 바꾼다. 기존 roof front는 같은 D callback과 exact forest를 유지하고 입력 참조 토픽만 D Launch에서 remap한다. 후방 해석과 rear ray worker는 원래 연속 HDL64 raw source를 계속 받는다. MORAI 센서의 물리 설치/모델/개수/토픽/주기는 바꾸지 않는다. 현재 Main/roof가 동시에 처리한 원본 CDR도 각각 별도 archive manifest에 보존하며 전체 메시지 필드/SHA를 감사한다.

D53 집중71검사·2패키지 빌드 통과. 지문 `e8aa49907b027dd319a79861b85cbe891929a8e8a53ee3276b46aaab8aa02d1b`. 먼저 정지 상태30초 source/READY 연속 검사를 수행하며, 이 검사는 실제 추월 완료가 아니다. 결과가 통과한 뒤 기존 불변 좌표 증거와 새 원본 CDR 전달 증거를 연결한 D53 인증으로 실제 재시험한다. D 완료 반복 추월·정적 회귀·최종 선정 회귀·완료 커밋과 E/F는 모두 남아 있다.


D53 정지 관측 r1은30초 동안 센서READY/실제 정지를 유지했지만 시작 전 timeout1건을 현재 오류로 집계했고 별도 희망 공백0.35초 기준에서0.411초로 실패했다. 원본 실패 summary를 그대로 둔다. r2는 새 오류 카운터의 증가 여부와 원래0.6초 신선도·수신 나이·실제 정지 계약을 검사했다. 실제30초·결합242source·최대 공백0.346초·새 source 오류/timeout0·HOLD/latch0·단일제어 발행자·주행 비활성/실제 정지를 통과했다. 원본 CDR40개 및 receipt/source 로그를 각 관측 폴더에 보존했다. 차량 안전 기준은 변경하지 않았다. [D53 좌표/전달 연결](../config/s4_d/fixed_sensor_alignment_evidence_d53.json)은 기존 D47 강체 변환과 이 원본 전달 검증을 연결하며 실제 추월 완료를 인증하지 않는다. 같은 실행 소스의 실제 동일 배치를 재시험한다.


D53 실제 동일 배치는 약20km/h로 ENTRY/HOLD를 진행했지만19.52초 source stale로 정지·복원했다. `coordinated-delivery-latency-window-r1.json`에서 원본 source1795170222877000000을 전달했으나 roof만 `IMU_UNAVAILABLE`로 처리했고 다음 준비 timeout까지 지연됐음을 확인했다. 그 시각−1ms의 유효한 원본 IMU가 bag과 전방 main detector에 존재했다. roof의 독립 Best Effort reader에서 해당 시각 자세가 누락된 것과 실제 원시 센서 전체 단절을 구분한다. `roof-imu-gap-original-raw-window-r1.json`에 원본 수신 시각/공분산을 보존했다. cgroup CPU quota는 max, throttle0으로 quota 가설은 확인되지 않았다. 안전 기준을 늘리지 않았고 D53은 실패다.

D54는 `imu_transport.py`의 작은 전용 수신자가 기존 `/Imu` 원본 CDR을 받고 그대로 내부 Reliable 토픽으로 전달한다. D의 main/roof-front/roof-rear 검출기와 rear ray worker만 이 메시지를 원래 IMU callback으로 처리한다. source stamp·orientation·covariance·gyro·acceleration·전체 bytes/SHA를 보존하며 자세 보간·가짜 sample·나이 갱신을 하지 않는다. 기존 Localization/Control과 완료 Perception 소스·기본 Launch·센서 설정은 바꾸지 않는다. 각 기존 변환 파일에 추가된 것은 import와 reader 연결뿐이며, 이 두 구문을 제외한 AST 전체가 D53 실행 source와 동일함을 `d54-imu-transport-only-ast-proof-r1.json`에 보존했다. 기존 IMU±50ms pairing·0.6초 source 계약·모든 차체/경계/제어 안전 기준은 그대로다.

D54 집중72검사·2패키지 빌드 통과. 지문 `3478eea57c029f880d49d393d91462c68de8c1e30b43276b9cf53429732a94d6`. 원본 IMU byte/field 독립 감사 도구 `tools/s4_d_imu_transport_audit.py`와 원시 relay 토픽 기록을 추가했다. 현재 정지 source 검증을 수행하며 아직 실제 추월 완료가 아니다.


D54 실제 동일 배치는 주행 중 센서HOLD와 ID 분리를 해소했고 약20km/h로 HOLD까지 진행했다.20.15초 원래 복귀 gate의 관측 중심 기반 전방 여유7.8629m<8m로 `D_RETURN_FRONT_GAP_UNPROVEN` 정지·복원했다. 안전 기준을 낮추지 않았다. 정지 source 검증은30초·결합243source·최대 공백0.343초·원본 IMU CDR847개·새 오류/timeout/HOLD0이었다. [D54 좌표/전달 연결](../config/s4_d/fixed_sensor_alignment_evidence_d54.json)에 기존 변환 AST 동일성과 실제 원본 전달을 연결했다. 관측 보고서의 이전 probe 경로 오기는 원본 summary를 고치지 않고 `d54-passive-reference-errata-r1.json`으로 바로잡았다.

D55는 복귀 계획에 기존 최악 source age0.6초의 lead 전진 거리, 관측 위치2sigma, 원래0.5m 조기 복귀-stage trigger를 추가 여유로 예약한다. 실제 복귀 최소8m는 그대로이며, `return_safety.py`가 NPC 상태를 현재 source 시간까지 전진시키고 기존 공분산·1.5m/s² 운동 불확실성 envelope의 전방 끝을 사용해 보수적 여유를 판정한다. 오래된 NPC 중심과 현재 Ego를 바로 비교하던 낙관적 차이를 없앴다. 추가 공간이 실제143m native 경로 안에 없으면 후보를 거부한다. 기존 차체·경계·조향·횡가속도·source·제동 gate를 삭제하지 않는다.

D55 집중74검사·2패키지 빌드 통과, 지문 `e310e2a49d6969f428c205fd5de74ce2f8caf226326fb5e3f4838b2edda5e58c`. 가속 지연 회귀의 기대값도 새 추가 예약 여유를 포함하도록 강화했다. 실제 D54 초반 관측26source의 비실행 재생에서 모두 실제143.0168m 안의 복귀/인계 길이를 예약할 수 있었다. 근거 `d55-d54-finite-return-reservation-replay-r1.json`은 실제 주행 성공을 대신하지 않는다. D54의 좌표/원본 전달 의존 파일 SHA는 그대로라 해당 인증을 재사용한다. 현재 source를 고정하고 같은 MORAI 배치를 준비하며, 이 시점의 저장은 **D 미완료 체크포인트**다. E/F는 미착수다.

저장 공간은 원래 복원된 과거 S4 실험의 닫힌 bag도 명시적 허용 루트의 하위 시험 폴더에서 원본 전체 SHA·크기 왕복 일치를 검사해 확보한다. 원래 success/null/실패·복원 판정은 영수증에 그대로 남긴다. v61/A/B/C 완료 결과 루트는 계속 제외하며 성공/실패 메시지를 제거하지 않는다. 실제 압축 대상/복원 명령/byte proof는 `legacy-nested-closed-bag-preservation-batch-r1.json`과 각 원래 시험 폴더의 `lossless-bag-preservation.json`에 있다.


D55 첫 시험은 실제 출발 전 VALIDATING과 이전 DISABLED 토픽의 수신 순서 차이로 관측기가 거부했다. 물리 제어 및 안전 gate는 변경하지 않고, 현재 필수 감독 토픽을 함께 갱신하며 정확한 정지 interlock만 허용하도록 관측기를 수정했다. D55r2는35초 NORMAL 추종 후 추월 미완료로 실패·복원했다.4.18초의 유효 후보는 원래 source age0.51438초>0.5초 진입 gate로 거부됐고 계산189.89ms 중 NORMAL78.38ms·PP55.30ms였다. 초기 후보의 유한 native 공간 부족과 이후 source 지연/예측 충돌을 구분하며 안전한 추월 불가능의 물리적 증명으로 해석하지 않는다.

D56은 별도 D planner에서 동일 불변 source/pose에 대한 NORMAL 안전 계산과 미래 충돌 PP 계산을 병렬 수행한다. 모든 작업을 예외 상황까지 join하고 원래 raw 차체·경계·정적 경로·동적 예측·후방·0.5초 진입/0.6초 source 검사를 전부 통과한 뒤에만 진입한다. 기존 A/B/C/v61 소스와 기본 Launch는 변경하지 않았다. 초기 검사1실패는 이전 순서를 가정한 fixture의 PP stub 누락이었으며 원본 로그를 보존했다. r2 집중81검사 통과·2패키지 빌드 성공. 실행 지문 `14807bb0d2bfa2f27e749fd83784aeacaad996391817c5c3d7852a9a2a113b71`, `d56-runtime-frozen-manifest-r1.json`에 native binary와 D54 좌표/전달 의존 SHA를 연결했다. 현재 동일5m/30m·Ego20/NPC10 실제 MORAI 재시험을 진행하며 성공이나 D 완료로 집계하지 않는다.


D56 실제5/30 배치는 ENTRY→HOLD·약20km/h까지 진행했으나12.246초 `SENSOR_SOURCE_STALE`로 실패·장면 복원했다. source age0.60867초로 원래0.6초 한도를 넘었고 완주/복귀 성공이 아니다. 독립 감사에서 충돌0·빈 경로0·금지/물리 경계0·도로 미증명0, **armed sensor HOLD1개**였으며 동적 추월 감사는 실패다. 추적·광선·원시CDR·IMU 감사는 통과했고 IMU539source의 원래 모든 필드가 같았다. 원본 LiDAR bag은 계속 수신했지만 경량 rear raw relay가11.615~12.195초의0.580초 source 공백을 보였다. 당시 coordinator timeout은 증가하지 않았으며 geometry 계산 과부하와 실제 물리센서 전체 단절을 원인으로 단정하지 않는다. 근거 `d56-source-latency-failure-window-r1.json`, `d56-exact-raw-epoch-availability-r1.json` 및 원시 bag을 보존한다.

D57은 고정 후방 LiDAR의 원래 BEST_EFFORT pub/주기/모든 물리 설정을 유지한 채 D 전용 독립 ROS 수신 프로세스 하나를 추가한다. 두 프로세스가 받은 완전한 원래CDR의 source/길이/SHA를 검증하고 하나의 canonical 원본 참조 발행자가 단조 source만 발행한다. 같은 source의 다른 bytes는 integrity fault로 고정해 이후 발행을 중지하며, 늦거나 오래된 메시지는 시각을 갱신하지 않는다. 원래 CDR decode/file helper의 AST가 동일함을 보존했고 변환·점·필터·센서/차체/경계/제어 안전 기준은 변경하지 않았다. 집중85검사·2패키지 빌드 통과 후 실제 정지30초 원본 일치/연속 검증 중이다. 새 센서 배치의 완결 추월은 아직0회이며 D/E/F 미완료다.


D57 정지30초 실제 검증 통과: 결합267source·최대 공백0.233초, IMU 원본831source 검증, 두 수신 경로의 중복648source 일치, 독립 경로51source 채택, 새 오류/timeout/HOLD0. `d57-coordinated-passive-r1/summary.json` 및 [D57 좌표/전달 인증](../config/s4_d/fixed_sensor_alignment_evidence_d57.json)에 연결했다. 초기 coordinator timeout3은 평가 시작 전 누적이며 평가 중 증가0이다. 실행 지문 `884747826a8e23e4c0e68e5784f9a66ab0bf80f825bcbbaacec3735cbb8e3f83`. 이는 정지 원본 전달 검증이며 실제 추월 성공을 대신하지 않는다. 같은5/30·Ego20/NPC10·NORMAL18이상3초의 실제 MORAI 재시험을 시작했다.


D57 첫 실제 시험은4.602초 NORMAL에서 source age0.63843초로 중단·복원됐다. 이 구간 canonical 원본의 최대 공백은 약0.326초로 D56의0.580초보다 줄었지만, 새 결합 프레임이4.413초 발행된 동안 이전 source로 NORMAL fallback 계산137.8ms가 실행돼 감독 callback이 지연됐다. `d57-source-gap-window-r1.json`에 원시·canonical·paired·두 detector·tracking·Planning 시각을 보존했다. 원본 CDR/IMU 감사는 통과했으며, 짧은 미완결 시험의 추적/광선/동적 감사 실패를 성공으로 바꾸지 않는다.

D58은 원래 source/producer/receipt/steady/pose/auxiliary deadline의 남은 시간에 대해 lateral admission뿐 아니라 NORMAL fallback의 최근 계산 예산도 검사한다. 예산이 없으면 경로/명령/시각을 새로 발행하지 않고 queued 원래 입력을 받을 시간을 준다. 이미 만료되거나 fault인 입력은 deferral 없이 기존 정지 로직으로 전달한다. 기본 Control watchdog·0.6초 source 한도는 유지한다. 집중90검사(r2)·2패키지 빌드 통과, 지문 `f44bb4340d7b316ad792d237f12eb88a6538719fa421b4cf965c70ab598dbf86`. r1의5실패는 mock node의 rear diagnostic fixture 누락이었고 원본 로그를 유지했다. 변환/원본 전달 의존 SHA는 D57과 같아 D57 정지 검증 인증을 재사용한다. 같은5/30 실제 재시험을 진행한다.


D58 첫 실제 시험은arming 응답5.05초 동안 실제 속도0인 상태에서5.512초 source/input timeout으로 중단·복원했다. D58의 fallback deferral 자체는 남은0.0487초<계산0.16초에서 발행 없이 대기한 사실을 확인했다. 이때 bag 원시IMU 및 원래Localization source가4.900→5.202초(0.302초), 전방 LiDAR4.912→5.279초(0.367초)로 끊겼고, source4.912 cloud는 기존 자세 최대 결합 공백0.25초를 넘겨 두 detector에서 LOCALIZATION_UNAVAILABLE이 됐다. 전체 센서의 원시 source 공백과 D 내부 relay 누락/계산 지연을 구분한다. `d58-arming-deadline-latency-window-r1.json`, `d58-detector-input-source-failure-window-r1.json`, `d58-raw-imu-localization-source-gap-r1.json`과 원시 bag을 보존했다. 동일 D58 지문/설정으로 r2를 진행하며 실제 정상 주행 성공으로 세지 않는다.


D58r2 실제 시험은 센서HOLD0·나머지5종 안전지표0, 추적/광선/CDR/IMU 보존 감사를 통과했지만21.149초 복귀 gate의 보수적 여유4.9186m<8m로 중단·복원했다. 사후 SDK 실제 차체 front gap은 약8.5208m였으며 이 정답을 Planning에 넣지 않는다. 관측 공분산과 source 시각을 포함한 더 보수적인 값 때문에 거부한 것이고, 해당 배치를 물리적으로 불가능하다고 단정하지 않는다.

D59는 D 전용 완결 궤적의 초기 예측 복귀 시점 뒤에 최대12m의 추가 HOLD를 실제 유한 지도 공간 안에서 예약한다. 기존 복귀 transition 길이·native 인계 tail을 그대로 남기고 끝점 전0.5m까지 사용 가능한 경우에만 추가한다. 이 공간은 새 관측을 얻을 기회이며 복귀 허가는 여전히 현재 공분산 envelope의8m 여유·동적/원시 충돌·도로/경계·PP/조향/횡가속도·센서 신선도를 모두 요구한다. 기본/static/A/B/C 노드는 수정하지 않는다. 집중91검사·2패키지 빌드 통과, 지문 `5ffdaf8c110799cf9ef6438e142912f936da398b85651e89598e345aa3664311`. 초기 지점1.5m/NPC25m에서 먼저 실주행하며, seed2026112059의 서로 다른 위치/거리 반복 계획을 별도 manifest로 남겼다. 아직 성공이나 완료 판정은 아니다.


D59 실제1.5/25 배치는6.499초 AVOID_ENTRY에서 `D_LIVE_D_PREDICTED_TRAFFIC_CONFLICT`로 중단·복원했다. 현재 센서는READY였고,2초 앞 공분산 교통 envelope의 간격0.396968m가 기존0.4m 기준에 미달했다. 이 값을 반올림해 통과시키거나 여유를 낮추지 않는다.

D60은 D 동적 에피소드에서만 진입18km/h·HOLD/RETURN20km/h의 명시적 속도 정책을 추가한다. NORMAL과 정적 회피는 원래 경로를 따르고, 원래 더 낮은 안전 cap이 있으면 우선한다. PP/교통 충돌 검증의 상한은 여전히20km/h이며 ENTRY 교통 envelope 하한은18km/h까지 넓힌다. 후방 노출 시간도 더 느린 진입 속도로 다시 계산하고, 복귀 예약에는 ENTRY 지연을 추가했다. 원래 차체/도로/경계/조향/횡가속도/source gate는 유지한다. 전용 planning_20.yaml에 `phase_d_entry_speed_kmh: 18.0`를 보존하고 기본/v61/A/B/C 프로필은 변경하지 않는다. 집중92검사·2패키지 빌드 통과. 현재 전체 선정 회귀를 수행하며, 완료 후 동일1.5/25 실제 배치를 재시험한다.


D60 지문 `e9c57189a9aac81ec6735d859e974ded9b52c29ecc37f0c99a3ebacb9828c394`. 선정713검사 전부 통과(170.06초, skip/failure/error0), 집중92검사·2패키지 빌드 통과. `d60-selected-regression-command-r1.json`, XML/log 및 `d60-runtime-frozen-manifest-r1.json`에 연결한다. 종료된 과거 S4 성공 bag25개도 명시적 legacy/success 범위 안에서 전체 원본 SHA/크기 왕복 일치 후 압축 보존했다. 원래 success 판정과 복원 방법은 각 영수증 및 `d60-legacy-closed-bag-preservation-batch-r1.json`에 남았으며 v61/A/B/C 완료 결과 루트는 변경하지 않았다. 같은1.5/25 실제 MORAI 재시험을 시작하며 아직 D 완료로 세지 않는다.


D60 첫 실제 시험은 /ctrl_cmd 가속0.6·제동0·목표20·NORMAL_DRIVE에도 Ego 실제 속도0, SDK 실제 제동0.65가 계속 유지돼35초 미완료였다. 이 실행에서는 속도 정책 성능을 평가할 수 없다. 종료 후 ROS 정지 명령이 실제 적용되지 않아 원래 장면 복원 도중 경사에 따라 차량이 굴렀고 기존 summary의 restored/final_stop는 기록되지 않았다. 이를 일반 성공/복원으로 바꾸지 않는다. 실제 제어 수신과 연결 Discovery의 불일치이며 내부 DDS 원인까지 확정한 것은 아니다.

즉시 시험을 중단하고 SDK 직접 제동1·P기어·속도0으로 실제 정지를 확인했다(`d60-emergency-sdk-brake-r2.json`). 정지·drive비활성 상태에서 MORAI의 Ego Network 제어만 동일 MoraiCmdController/ROS2 `/ctrl_cmd` 설정으로 Disconnect→Connect했고 Sensor Setting/Load/Reset이나 센서 값은 건드리지 않았다. 정지 ACK에서 ROS제동0.8과 SDK 실제0.8 일치를 확인했다. 이후 **최초 사용자 원래 장면**의 위치/방향 및18경유지·파라미터를 복원하고 D기어·ROS0.65=실제0.65·실속도0·READY·단일제어·원래 D60지문을 검증했다. 별도 `d60-failed-trial-and-original-scene-recovery-r1.json`에 이 복원을 보존하며 원래 실패 summary는 수정하지 않는다. 같은 실행 스택·코드에서 r2 실제 배치를 수행한다.


D60r2는 제어 연결 복구 후 실제 가속을 재개했지만4.057초 출발 직후 센서HOLD로 중단·복원했다. 진입 후보의 모든 안전 계산 후 source age0.51394초>0.5초로 거부한 다음 NORMAL을 중복 계산하여 원래 source0.6초 한도를 넘은 순서를 확인했다. 해당 후보의 rear/PP/map/traffic 계산216.28ms와 `D_ADMISSION_SOURCE_AGE_MARGIN`을 보존한다.

**D61은 Phase D의 실험판 이름이며 완료된 정적 v61과 별개다.** 원래0.5초 진입 source gate에서 거부된 선택적 후보에 대해서만 해당 계산 회차를 취소해 중복 NORMAL 계산/추가 worker 제출을 하지 않는다. D owner만 전용 cancellation을 처리하며 새 motion Local Path/양의 목표 속도를 발행하지 않고 원래 sensor와 distance budget gate를 재평가한다. 일반 예외의 기존 INVALID_AVOIDANCE_RESULT 정지 처리, 실제 센서 fault, 기존 Control watchdog·source/거리/차체/경계/PP·교통 한도는 유지한다. cancellation은 주행 허가가 아니며 입력이 실제 만료되면 기존 정지를 그대로 적용한다.

D61 집중95검사(r3)·2패키지 빌드(r2) 통과, 지문 `b8396760cd1e20140d1c28dfe61dfaadf43ee3c090c3395cbd5b44a5de8590e9`. r1 fixture의checks 누락 실패는 별도 로그로 남겼다. D60의 선정713개 결과는 D61 최종 선정 회귀를 대신하지 않는다. 새 기동에서는 제어 publisher를 추가하지 않는 read-only SDK/ROS observer로 실제 제동0.8→READY0.65의 적용을 확인한 영수증까지 요구한다. 이 검사가 실패하면 Discovery/READY만으로 출발하지 않는다. 같은1.5/25 실제 시험을 진행하며 D/E/F는 여전히 미완료다.


D61 첫 고정 센서 실제 추월 `d61_fixed_start1p5_npc25_pass20`가 모든 독립 감사를 통과했다. NORMAL→ENTRY→HOLD→RETURN→NORMAL, 실제 차체 최소2.175988m·복귀 전방 최소12.183275m·NORMAL 실제/목표18이상3.007903초, 최대patherror0.079643m, 피크20.4125km/h였다. 원래6종 안전 지표는 모두0이며 추적·판단 광선·완전 원시CDR·IMU 검증도 통과했다(IMU1070원본source 모든 필드 일치). 각 감사 파일/원시 bag/runtime 지문은 해당 결과 폴더에 있다. 이는 새 고정 센서에서 첫 **검증 완료 개별 추월1회**이며 Phase D 완료는 아니다.

기존 D59/D60 seed 배치 계획은 실행되지 않은 계획으로 보존했다. D61 seed2026112061의 첫 위치1.201m는 준비 단계에서 이전 연결A323으로 지도 매칭돼 `CURRENT_LINK_OUTSIDE_SAVED_ROUTE`로 출발하지 않았다. drive 시작/bag 시작이 없고 장면복원 성공이며 실제 추월 실패나 성공 횟수로 세지 않는다. 원래 지도/경로 guard를 유지하고, 새 seed2026112062의 초기 지점2~4m·간격23.5~24m를 별도 r2 manifest로 생성해 junction 초기 매칭을 제외했다. 실제 source와 프로필은 D61 그대로다. 두 반복 시험의 실제 결과와 감사가 남아 있다.


## D62–D63 복구 및 재검증 중 — 완료 아님

D61의 한 번의 완결 추월은 해당 지문 `b8396760…8590e9`의 역사적 성공으로 보존한다. 다음 배치(Ego3.634m/NPC27.242m)는 복귀 관측 여유5.249m가 원래8m 기준보다 작아 정지했고, 상대속도 p95 1.054815m/s도 기준1m/s를 넘었다. D62는 검증된 유한 native 구간의 남은 HOLD 길이를 모두 사용하도록 하고, 상대속도에만 원시 ROS Ego 위치의 source-time 0.3초 변위를 적용했다. 같은96source의 별도 replay p95는0.698628m/s다. 절대 NPC 속도 추정과 C 완료 소스, 안전 한도는 바꾸지 않았다. replay는 실제 최종 주행 자격을 대신하지 않는다.

D62의 실제 시험은 Planning exit−11(SIGSEGV)로 실패했다. 전 센서 DDS 단절로 분류하지 않는다. 병렬 공유 지도/GEOS 접근을 위험 후보로 확인했으나 정확한 native 함수의 원인은 stack/core 부재로 확정하지 않았다. Control watchdog의 실제 브레이크0.8을 확인하고, 소유 launch group과 orphan worker만 모두 종료했다. `d62-stopped-owned-group-after-planning-segv-r1.json`, `d62-physical-original-parked-recovery-r2.json`에 Ctrl0 및 원래 사용자 장면 복원을 남겼다. SetTransform이 D gear를 복구하므로 마지막 teleport 후 P를 재적용했다. 실제 브레이크는0.8이며 요청1.0과 혼동하지 않는다.

D63은 공유 geometry admission을 소유 thread 하나에서 원래 안전 검사 순서대로 실행한다. 별도 process의 지도 복사본은 유지한다. source 마감 취소 다음에는 선택적 재탐색보다 원래 native 추종의 완전 검증·발행을 먼저 수행한다. 취소가 source/receipt/producer 시각을 갱신하거나 신선도 한도를 늘리지는 않는다. SIGSEGV 조사용 faulthandler도 켰다. 현재 지문은 `11906a9f7a1d784a70e5865b9a971c1fcef4613d037052c95ec9127c25eaafcb`, 집중99검사와2패키지 빌드 통과다. 선정713개는 D60 증거이며 D63 최종 회귀가 아니다.

D63 첫 시도는 실제 출발 전 속도 약0에서 시험 observer의 StopIteration으로 실패했다. MORAI Spawn 응답은 새 ID를 성공으로 반환했지만 GetActorState/GetAllActorsState는 D62 pooled vehicle의 이전 ID를 반환했다. 정지 재현5회에서 확인했다(`d63-stationary-sdk-actor-identity-probe-r1.json`). D 전용 시험 도구는 원래 inventory와의 차집합이 정확히 차량1대이고 실제 배치 오차0.5m 이내·정지 상태인지 확인하여 실제 ID를 감사·정리에 쓴다. SDK 데이터는 Planning 입력으로 사용하지 않는다. 원래 실패 summary를 고치지 않고 별도 복원 영수증과 probe cleanup을 보존했다. 같은 D63 실행 스택을 재기동하지 않고 r2 실제 시험을 수행 중이다.

현재 D 미완료, E/F 미착수. 새로운 지문의 반복3배치, 기대 추종, 정적 Lane/Offset/자연 복귀 실제 회귀, 최종 선정 회귀와 보존·완료 커밋이 남아 있다. 센서 물리 설정과 완료 v61/A/B/C 소스·프로필은 보존한다.


D63 r2는 canonical ID가 일치했지만 K7가 unpause 직후 소멸해 Ego가 출발하기 전에 실패했다. 원래 장면 복원은 이번에는 성공했다. 별도 정지 Ego 시험에서 route 재지정·AI off/on·처음부터 unpaused 생성 모두 같은 소멸을 보였다. 풀링 ID 이상과 소멸의 내부 MORAI 원인은 확정하지 않는다. Scenario Edit의 실제 모델 목록에서 K5 옵션을 읽고 종료했으며 센서 설정·Load·Reset은 사용하지 않았다. K5는 정지 Ego probe에서 정상적으로 이동했고 종료 시 시험 객체만 제거했다. D 도구의 `--npc-model`은 배치·사후 감사 전용이며 Planning에 전달하지 않는다. 생성 직후와 unpause 후 출발 전 실제 inventory를 각각 확인한다.

D63 `d63_fixed_start3p634_npc27p242_k5_pass20_r3`는 실제 NORMAL→ENTRY→HOLD를 수행하고 최고20.440km/h에 도달했다. 복귀 전 보수적 간격5.1377m<원래8m로 `D_RETURN_FRONT_GAP_UNPROVEN` 정지했다. 최종 추월 성공으로 계산하지 않는다. 원래 장면 복원 성공, 독립6종 안전 감사 전부0, 추적/ray/원본CDR/IMU 감사 통과다. 상대속도 p95 0.470131m/s, 위치 p95 0.411540m, 절대 속도 p95 0.433421m/s, ID와READY100%다. tag=`d63-k5-failure-r1`. 유한 지도 내 복귀 예측 여유가 실제로 충분하지 않았던 실패로 보존하며 물리적으로 절대 불가능하다고 단정하지 않는다.

혼합 이동/정지 NPC의 사후 분류는 별도 `tools/s4_d_tracking_analysis.py`에서 각 actor의 실제 시험 motion 설정으로 평가한다. 공통 C scorer는 보존한다. 이동 lead의 전역 기대분류를 정지 blocker까지 적용하던 observer 오류를 분리했으며 모든 숫자 기준을 그대로 유지한다. 단일 이동 시험에서는 C/D 관측기 전체 점수와 source별 row가 정확히 일치하는지도 별도 확인한다. D 전용 actor identity observer는 원래 객체·둘 이상의 새 객체·잘못된 배치·이동 중 생성·차량 외 객체를 승인하지 않는다.

D63 최종 후보의 선정 회귀 **728개 통과**(232.07초, `d63-selected-regression-r1.xml/.log`), 현재 집중99검사·2패키지 빌드와 연결한다. C/D 단일 이동 observer는 전체 점수·source별 row가 정확히 일치했다(`d63-homogeneous-c-d-observer-equivalence-r1.json`). 별도의 과거 종료 bag25개를 원본14.81GiB→5.15GiB로 무손실 보존했고, 매 파일 전체 복원 SHA/크기 일치 후 중복 plaintext 표현만 해제했다. 원래 성공·실패 판정과 로그는 바꾸지 않았다. 완료된 v61/A/B/C 결과 루트에는 이 압축을 적용하지 않았다.


## D64 부분 관측 추정 수정 — 실제 재검증 중

D63 Ego5/NPC25 K5 시험은 복귀 여유보다 앞선 문제로 실패했다. 실제 원시 source 재생에서 ID1→2 전환을 확인했고, `SceneMemory`는 원래 설계대로 미확인 ID1을 지우지 않아 가짜 정지 차량 가설이 남았다. 목표 속도가0까지 내려간 후 NPC가 멀어져 `D_LEAD_TRACK_UNAVAILABLE` 정지했다. 이번 시험도 6종 안전 감사 전부0이며 추월 완료로 계산하지 않는다.

원인 재현은 `d64-partial-axis-prototype-replay-r1.json`이다. 무손실 bag을 새 view로 복원한 뒤 같은 원본 센서277프레임을 재생했을 때 기존 ID/missed 변화가 실제277/277 모두 일치했다. 보이지 않는 축의 지지 구간 경계가 점 측정처럼 Kalman 갱신과 속도 회귀에 들어가 불확실성이 과도하게 줄었다. 이후 실제 면이 드러나면서 가설 평균이 바뀌자 3m 단순 거리 제한 및 좁아진 공분산 때문에 같은 차량이 새 ID가 됐다.

D64는 구간 제약을 association에만 쓰고 직접 관측된 축만 상태·공분산·속도 회귀에 갱신한다. 별도의 평균거리3m gate를 제거하고 원래 차원별 covariance gate6.635/9.21을 유지한다. 이는 추정 연계 규칙 변경이며 충돌 여유·8m 복귀 간격·센서0.6초·조향·횡가속도·도로·B2/C3 한도를 바꾸지 않는다. 미확인 차량 기록을 시간 만료만으로 삭제하지 않는다. 같은 replay 후보는 ID1 하나를 유지했다. replay는 실제 주행 성공을 대신하지 않는다.

D64 지문 `0e39259fbf5ef3817d36ebdc8ef10252e7d533f3c25af6aedfc76f8e149c93d5`, D 패키지94검사(새로운 구간/면 전환·인접2차량·outlier4검사 포함)와2패키지 빌드 통과다. 728선정 회귀는 D63 결과로 구분한다. 안전 정지·소유 worker 전체 종료·Ctrl0·실제 P 정지를 확인한 뒤 수정/빌드했고, 새 단일 스택의 source·파라미터·실제 브레이크0.8→0.65 ACK 후 동일 실패 배치를 재시험한다. Normal safety가 요구한 cap과 보존 차량의 source/ID/경계를 D debug에 추가해 이후 원인을 추적할 수 있게 했다.

D64 Ego5/NPC25 K5 실제 재시험은 ID1을 유지하고, 원래 ID ghost에 따른 cap0 정체 없이 ENTRY/HOLD 최고20.366km/h를 수행했다. 위치 p95 0.393963m·상대속도 p95 0.437540m/s·절대속도 p95 0.366652m/s·ID/READY100%로 추적 감사 통과다. 그러나 고정 return station95.863m에서 보수적 간격4.5198m<8m로 정지했으며 완료가 아니다. 원래 장면 복원 성공, collision/B2/C3/도로 미증명/센서HOLD0이지만 **미설명 빈 경로1건**이 안전 정지 시각1795182320733269825에 집계됐다. 같은 cycle의 STOP 발행과 bag 수신 간 정확한 원인은 아직 별도 확인 전이다. 6종 전부0이라고 기록하지 않는다. 모든 source/ray/CDR/IMU 감사와 무손실 bag 복원 검증은 보존했다. 이후 같은 소스로 초기 간격16.5m와 별도 seed2026112064 배치를 재검증하며, 실패 시 자동으로 다음 배치를 중단한다.


## D65 첫 관측 표면 정합 — 현재 실제 재검증 중, D 미완료

D64의 짧은 간격 배치는 NORMAL에서 저속/정지해 제한시간 내 추월하지 못했다. source 첫 관측에서 같은 NPC가2개 ID로 생성됐고, 이후 남은 UNKNOWN 기록이 감속을 요구했다. 새 배치의 충돌·빈 경로·금지 B2·물리 C3·도로 미증명·센서HOLD는 전부0이며 원래 장면 복원 성공이다. 이를 성공 추월이나 의도된 기대 추종으로 집계하지 않는다.

D65는 센서 원점을 바꾸지 않고 D 관측 모델만 수정했다. 양쪽 고정 LiDAR 원점에서 같은 가시 면이 증명되고, 차량 반대 축 폭이 prior의80% 이상 관측되면 단순한 두 축 span 대소 비교 때문에 끝면이 구간으로 뒤집히지 않게 한다. 반대 축 지지가 부족하면 여전히 미관측 구간이다. 처음 등장한 두 표면의 두 축 중심이 각각 직접 측정되고, 중심 차이0.75m 이내이고, 모든 실제 표면이 한 passenger body의 기존 길이/폭 제한 안에 들어가며 유일한 결합일 때만 하나의 관측으로 합친다. 인접/직렬 다른 차와 미관측 midpoint는 이 규칙으로 합치지 않는다. 모든 원시 충돌 조각은 유지한다.

D65 현재 지문 `76345e798423ff88084a47089b540c6d98f00a0084885716c5b83b576935b433`. 부분 축/직접 면 전환·첫2표면·인접2차량을 포함한 D 패키지97개 검사, 선정 전체735개 검사(172.49초),2패키지 빌드 통과다. 같은 원본277프레임의 별도 D65 replay에서도 ID1 하나를 유지했으나 이것을 실제 주행 성공으로 세지 않는다. 현재 고정된 같은 지문으로 Ego5/NPC21.5m부터 실제 재시험한다.

종료된 전송 scratch104묶음 원본6.44399GiB→archive4.05968GiB를 각 파일의 전체 tar 복원 SHA·크기 일치로 확인했다. 영수증을 먼저 저장한 뒤 중복 scratch만 해제했으며 bag/영구 trial archive는 바꾸지 않았다. D61 첫 성공·seed 실패·D63 K5 실패의 닫힌 bag3개도 같은 완전 복원 증명으로 보존했다. 원래 성공/실패 summary는 그대로다. `d65-closed-unique-scratch-preservation-r1.json`, `d65-closed-audited-bag-preservation-r1.json`를 따른다.


## D66 차선 내부 여유 후보 추가 — 실제 재검증 중

D65 동일16.5m 배치는 ID/센서/경계 문제 없이 NORMAL 추종을 했으나 추월 자격은 얻지 못했다. 초기 후보의2초+source0.6초 예측 차체 여유0.645m가 기존0.7m 예약 기준에 못 미쳤고, 뒤늦은 후보는 복귀 공간/전방 경로를 증명하지 못했다. 실제 최고20.095km/h, 이후 약10km/h 추종이며6종 안전 감사 모두0·원래 장면 복원 성공·추적/원본CDR/IMU 감사 통과다. 판단 ray 감사의 허가 source0은 누락이 아니라 실제 횡방향 허가가 없어서이며 추월 성공으로 계산하지 않는다.

D66은 `planning_20.yaml`에0.6m 차선 내부 여유 후보를 추가했다. 검색 후보의 지원 범위만0.5→0.6m로 확장하며0.7m 예측 예약·0.4m live 충돌/추종 여유·물리 차체·B2/C3·도로 포함·8m 복귀·횡가속도/조향·sensor0.6초를 그대로 검사한다. `clearance_pair`가 원래 native 선과 더 긴 transition 예약을 유지하는 단위 검사를 추가했다. 기존 D15 프로필/기본 launch/v61/A/B/C는 바꾸지 않는다. 지문 `59cd08304f8626dc21ebb8498f2bacce1734e17e47a60ac59792b6c34317c380`, D 패키지99검사·2패키지 빌드 통과다. 선정735검사는 D65이며 현재 최종 회귀가 아니다. 같은 실패 배치16.5m부터 실제 재시험하며 완료 판정은 보류한다.


## D67 수신 공백 분리 및 정지 비교

D66 초기 간격20m 실제 ENTRY/HOLD 중 sensor source0.610256초로 정지했다. 고정 센서/기본 제어 실패와 D 원본 수신기별 누락을 분리한 상세 기록은 [전송 진단](s4_d_transport_diagnostics.md)을 따른다. D67의 명시적425,984바이트 실제 소켓 용량을 확인했지만 정지30초 최대 완성 source 간격0.547초로 실주행을 보류했다. 추가8MiB 비교 프로필과 실제 용량 hard gate를 준비했으며, 호스트 sudo 인증이 필요해 상한은 아직 변경하지 않았다. 안전 기준이나 센서 설정은 바꾸지 않았다.


## D69 — 기존 후방 ROI를 추적에도 사용 (실주행 판정 대기)

D68 UDP 전용 수신 프로필의 정지 30초 검사는 270개 coherent source, 최대 간격0.237초로 통과했다. 그러나 `d68_fixed_start5_npc25_k5_pass20_r3` 실제 주행은 23.196초에 전방 차량이 Ego 뒤로 이동하며 ID1 missed와 새 ID2가 분리돼 `D_LEAD_TRACK_UNAVAILABLE`로 정지했다. 실제 무장 구간의 센서 HOLD는0이며 원본6종 감사는 모두0이다. 최고20.733km/h, 장면 복원 완료다. 전방 범위 C 추적 감사 통과를 후방 추적 성공으로 합산하지 않는다.

기존 추적기는 VLP16과 HDL64 전방 ROI만 융합했고, 기존 HDL64 후방 ROI는 안전 검사에만 사용했다. D69는 동일한 원시 HDL64 CDR에서 얻은 전·후 ROI를 물리 source 시각이 정확히 일치할 때 함께 추적한다. VLP16과의 기존20ms 한도는 유지한다. 후방 검출기는 D launch에서 coordinator가 선택한 기존 원시 CDR 포인터를 받아 불필요한 중간 source 처리를 줄인다. 센서·좌표 변환·원시 메시지·기존 신선도0.6초는 변경하지 않는다.

후방 ROI 상단−3m에서 잘린 조각을 완성 차량의 실제 면으로 간주하면 위치 추정이 틀어진다. 차량 위치 추정에서만 source Ego pose, 불변 센서 x0.431m, ROI 여유0.25m를 적용해 해당 조각을 제외한다. **모든 후방 원시 조각은 즉시 충돌·기억·경계 검사 입력에 남는다.** 관측하지 못한 공간을 자유 공간으로 처리하지 않는다.

닫힌 bag 재생에서 기존 ID 분리를191/191프레임에 재현했다. 동일 source 후방 자료가 존재하는156프레임의 후보는 ID1 하나를 유지했다. 이 결과는 실주행 추월·복귀 완료 증명이 아니다. 관련 자료는 `d69-three-view-rear-crop-boundary-replay-r4.json`, 원문 입력 및 SHA 근거 `d69-original-input-extraction-proof-r2.json`이다. D69 집중111검사와2패키지 빌드가 통과했다. 실행 지문은 `2e0d03e6da54243e17688a3beca6911226f4d41652001d0abcc8056815534374`; `d69-full-source-profile-before-actual.tar.gz`에 소스·프로필·native binary를 보존했다. 실제 정지·actuator·수신 검증 후 실패 배치부터 재시험한다. D 미완료이며 E/F는 착수하지 않았다.


## D70–D72 — 3관측 처리 예산과 무장 전 복구 확인

D69 실제 시험은 출발 요청67ms 후 관측자가 정지시켰고 실제 최고 속도는0.000003km/h 미만이었다. 이전 비활성 HOLD는 무장1.235초 전에 발생했으며 `recovery_pending=true`였다. 후방 ID 수정의 실제 주행 검증으로 집계하지 않는다. 첫 표본의 예외가 streaming emit보다 먼저 발생해 기존 원본 mission 감사는 `samples.jsonl` 부재로 실패했다. 원본 `samples-finalized.jsonl` 1행 및 원시 bag을 보존했으며6종0건으로 주장하지 않는다. bag 원본 SHA `e1a24787a6711680f7c6d001f88943f28247eda765646eefd3327398f441dd96`, 원본304709632bytes, zstd 무손실 전체 복원 검증 완료다.

D70은 겹침이 없는 표면 쌍의 map 조회를 생략하되 원본 half-minimum overlap·동일 차체·유일 매칭 조건과 모든 원시 조각을 보존한다. 실제 입력156개 시각의 상태·모델이 완전히 동일했고 처리 합계4.266→2.133초였다. 그러나 정지 검사에서coherent 최대 간격0.741초가 발생해 주행하지 않았다.

D71은 원본 `CloudCoordinator`·`CloudPairSchedule`을 상속한 별도 D 모듈에서 main·roof-front·roof-rear의 실제 READY 완료를 모두 기다린다. rear는roof와 정확히 같은 source여야 하며350ms 처리기한·20ms sensor pairing·150ms 새 원본 dispatch 한도와 CDR 쓰기/해시/원시 clock은 그대로다. 좌표 변환 파일은 기존 D57 정합 근거의 모든 SHA와 동일하다 (`d71-original-calibrated-transform-files-unchanged-r1.json`). 집중120검사 및2패키지 빌드 통과, 실행 지문 `fd6e831dbd7e47024ea0d855eee3569f0e4f94464020504c6628f6eb8ba815d0`이다.

D71 정지30초는276 source·최대0.223초·READY100%·새 HOLD0으로 통과했다. 배치 후 무장 전 관측자 검사가 입력 사이에 자연스럽게 증가하는 나이를 이유로 카운터를 계속 초기화해 실제 출발하지 않았다. 원본35개 시각 재생에서 추적 최적화 전후 결과는 같았고 처리 합계2.983→1.010초였다 (`d72-original-post-setup-join-equivalence-r1.json`). 동작 실패와 관측자 출발 차단을 구분한다.

D72는 ROS 알고리즘·YAML·DDS 프로필·지문을 D71과 동일하게 유지한다. 관측자는 기존 admission0.5초 이내의 안전한 입력 사이에서 새 시각3개를 기억하며, 실제 무장 순간에는0.3초 이내 입력과 복구 완료·정지·READY·단일 controller를 요구한다. 복구/장애가 있으면 모두 다시 기다린다. 원본 sensor0.6초 및 STOP 판단은 변경하지 않는다. 관측자5검사가 통과했다. 실패한 무장 전 표본도 요약에 모두 보존한다. 종료 시 전체 terminal row를 canonical `samples.jsonl`/`samples-finalized.jsonl`에 봉인하고 기존 streaming 파일은 별도로 보존한다. D72 정지30초는274 source·최대0.222초·READY100%로 통과했다. 동일 실패 배치의 실제 추월·반복·정적 회귀·D 완료 커밋은 아직 대기다.


## D73 — 선택적 추월 처리 예산을 단계별 확인 (미완료 체크포인트)

D72는 실제 NORMAL 최고19.986km/h로 주행했으나5.240초에 source age0.600118초로 정지했다. ID1은 계속 MOVING·not missed였다. 충돌·불필요한 empty path·금지 경계·C3·도로 포함 실패는0이며 실제 무장 sensor HOLD1건이다. 장면 복원 및 원본 bag 무손실 압축 완료. 이 실패는 v61 기본 NORMAL 알고리즘이나 후방 ID 분리로 집계하지 않는다. D의 선택적 추월 판단에서 normal162ms·path37ms·rollout55ms·timed18ms를 사용한 뒤, timed traffic 불허에도 NORMAL follow를 두 번째 계산하면서 같은 source의 잔여 시간을 소진했다.

D73은 기존 A 기억 알고리즘의 코드 본문·확인·보존·가림·후방 통과 판정을 유지하고, D 내부의 exact native inflation과 불변 Polygon 캐시를 해당 함수 namespace에 연결한다. 원시 조각과 기억을 제거하지 않는다. 실제30개 시각 재생에서 판정·기억 개수는 동일했고 프로파일 포함 합계2.090→1.802초였다. 무작위 이동·가림·재관측·후방 통과 입력에서 원본 기억 geometry와 내부 상태도 비교했다.

선택적인 lateral admission의 각 단계 전에 기존 source가 다음 작업을 위한0.5초 admission 여유를 갖는지 확인한다. 예산이 없으면 새 경로나 양의 속도를 발행하지 않고 취소하며, 기존 sensor/distance/watchdog 검사와 다음 신선한 시각의 fully checked follow를 유지한다. timed traffic 불허로 끝나더라도 이미 source 예산을 소진했다면 즉시 양보한다. 실제 안전 검사 불허는 기존 STOP을 유지한다. 0.6초 source/Control 한도와 차체·경계·도로·복귀8m 조건을 완화하지 않았다.

집중124검사·2패키지 빌드 통과. 실행 지문 `925556870694cc37d584b0f39a0fa5e22dfe107eb86c538d8f3fde8a55021f87`, `d73-full-source-profile-before-actual.tar.gz`, `d73-runtime-frozen-manifest-r1.json`, `d73-original-normal-decision-equivalence-r1.json`을 보존했다. D73 정지·실제 재시험은 진행 중이며 현재 지문의 완료 추월은0이다. D 미완료, E/F 미착수. 기존737 선정 검사는 이전 소스 결과이며 최종 D73 검사로 합산하지 않는다.


## D74–D77 — 전송 손실과 중복 차량 기억을 분리

D74는 표준 Polygon 직렬화 수정으로 집중127·선정765검사와2패키지 빌드를 통과했다. UDP 전용 정지 수신에서 실제 source HOLD 및 raw receiver socket drop을 확인했고 주행하지 않았다. 작은 수신 상한212992bytes의 자동 확대 시도는 실제 값이 바뀌지 않았다. 추가 AppArmor 해제 재시도는 자동 승인 검토가 거부해 실행되지 않았다. 호스트 사용자 직접 sysctl 요청은 이후 안전한 대체 전송 시험 성공으로 보류했다. 호스트 기본 수신 크기·MORAI 센서 구성은 변경하지 않았다.

D75는 [전용 SHM64MiB+UDP208KiB](../config/s4_d/dds_shm64m_udp208k.xml)로 정지90초 동안809 source·최대0.326초·READY100%·새 HOLD0·UDP drop 증가0을 확인했다. Fast DDS의 [공유 메모리 설명](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html)과 [XML 전송 설정](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/xml_configuration/transports.html)에 따라 명시적 segment 크기를 사용했다. 이것만으로 모든 source 손실 원인이 해소됐다고 단정하지 않는다. 실제 `d75_fixed_start5_npc25_k5_pass20_r2`는 NORMAL 최고20.065km/h,35초 동안 원본6종 안전 감사0·추적/원시CDR/IMU 감사 통과·장면 복원 완료였지만 추월하지 못했고 목표0으로 감속해 실패했다.

D75의16.477초에 같은 실제 NPC에서ID2가 생겼다. 옆면의 작은 조각을 뒤쪽 면으로 해석한 가상 차량 중심이 기존 예측 중심에서3m를 넘어서 별도 ID가 됐다. 이후 ID2가 누락·만료돼도 불확실한 차체 기억은 정상 보존되어 감속을 유발했다. 기억 삭제로 성공을 만들지 않았다. 수정 전 원본을 보존 묶음에서 분리해222개 source의 기존 ID를222/222 재현했다. D76은 모든 원시 꼭짓점이 기존 유일한 신선한 차량의 제한된 차체 지지 범위에 들어가는지로 대응한다. 모호한 두 prior·이웃 차선·앞뒤 다른 차량은 별개로 유지하고, 기존 공분산 gate와 한 차량 raw union 범위는 유지한다. 재생222개는ID1만 유지했으며, 기존 D68의156개 시각에서도ID1을 유지했다. prototype과 실제 구현의 추적 행은 두 입력 모두 정확히 같다. `d76-original-input-proof-r1.json`, `d76-frozen-before-tracking-package-proof-r1.json`, `d76-prototype-runtime-equivalence-proof-r1.json`을 따른다. SDK 정답은 재생 입력에 포함하지 않았다.

기하 준비도 판단 허가와 분리했다. source 예산 때문에 현재 차선 추종만 허용될 때도 별도 작업자가 준비를 할 수 있다. 준비된 결과를 위한 측정 비용 추정은 일반 준비 비용과 구분하며, source 예산 취소 시 불변 기하만 유지하고 다음 실제 입력에서 모든 허가 검사를 다시 한다. 기하 캐시로 주행 허가·시각·속도를 갱신하지 않는다. 실제 오류는 기존 STOP으로 전달된다. NORMAL 감속 원인과 기억 상태는 `normal_follow_safety`/`normal_follow_distance_context`에 보존한다. 집중134·2패키지 빌드 통과. 선정770검사는 마지막 기하 보존 수정 전 결과이며 최종 선정 회귀를 대기한다.

D76 첫 정지 확인은 관측자가 Ego/충돌 토픽을 아직 수신하지 못한 초기 discovery 상태여서 시작되지 않았다. 준비 후 측정하도록 보완했다. 두 번째는264 source·READY100%였지만 최대0.427초로 사전0.35초 작업 여유 목표에 미달하여 주행하지 않았다. 기준을 낮추지 않았다. 원본 UDP main/roof와 현재 canonical roof를40초 동시 관측했다. main372개/최대0.221초, UDP roof298개/최대0.519초, canonical 관측334개/최대0.427초였다. 공통273개의 원본 CDR SHA는 모두 같았고 UDP에서만 보인25개·canonical에서만 보인61개가 있었다. UDP 고유25개는 다음 canonical 관측보다 먼저 도착했다. 합집합 최대0.329초다. 참조 관측자도 메시지를 놓칠 수 있으므로 이 숫자를 publisher가 완벽했다는 주장으로 사용하지 않는다. 근거는 `d76-simultaneous-transport-comparison-analysis-r1.json`, `d76-distinct-original-udp-arrival-slack-r1.json`이다.

D77은 **기존** `rear_original_fallback_node` 하나만 명시적 UDP 프로필로 실행한다. 다른 노드는 SHM64MiB+UDP208KiB를 유지한다. 센서 추가·MORAI 연결 설정·발행 주기·XYZ/RPY 변경은 없다. 기존 `OriginalSourceLedger`가 완전한 원본 CDR의 source/길이/SHA를 검증하고, 중복·역순 source로 신선도를 갱신하지 않는다. 전용 환경 설정이 없으면 예비 수신자는 기존 주 프로필을 따른다. 관측 도구는 역할별 실제 프로필·실제 socket 용량과 두 XML의 SHA를 시험 전후에 검증한다. 역할검사2개와 관련 D검사127개를 통과했고2패키지 빌드 후 정지90초 비교 중이다. 실제 추월 완료로 집계하지 않는다.

현재 개발용 명시적 기동은 아래와 같다. 중복 스택 없이 주행 비활성으로 시작하며, 이 문구가 D 완료 승인을 뜻하지 않는다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_shm64m_udp208k.xml \
EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_208k.xml \
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:=/workspace/config/s4_d/planning_20.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_208k.xml
```

종료된 실패 D의 광선·CDR9개 원본14.376GiB는 파일별 전체 복원 검증 후9.042GiB로 보존했다. 추가4개 종료 실패 자료도 같은 검증을 수행했다. 각 trial의 `lossless-ray-source-preservation.json`에 모든 원본 파일 SHA와 복원 명령이 있다. 원본 ledger·bag·요약·실패 판정은 유지했다. CDR 감사 재실행 시 새 view의 `ray-source-archive`로 먼저 복원한다. 관련 도구는 `tools/s4_d_closed_ray_preservation.py`, 집계는 `d74-closed-ray-cdr-lossless-index-r1.json`, `d76-closed-failed-ray-batch-r1.json`이다. 도구가 만든1.730GB forensic 복원 중복만 원본 SHA 일치를 확인하고 해제했으며 `d76-released-forensic-duplicate-receipts-r1.json`에 근거가 있다. 기존 v61/A/B/C 보존 묶음과 유일한 D61 성공의 원시 광선은 변경하지 않았다.


## D78 — 세 원본 검출기의 제한된 파이프라인 처리

D77 원본 실패 구간은 `d78-original-d77-pipeline-stop-window-r1.json`, 판정은 `d78-d77-failure-classification-r1.json`에 있다. 단일 epoch의 rear 완료를 기다리는 동안 이미 받은 다음 원본이0.15초 전달 admission을 넘겼다. 이후 두 roof 원본은 bag 독립 수신자에는 있었지만 primary+fallback에서는 수신되지 않아, 마지막 완결 추적 source가0.6초를 넘겼다. 센서 자체 발행 중단이나 Lattice 실행 중 실패로 단정하지 않는다.

D의 `rear_cloud_coordinator.py`에 최대2개 in-flight epoch를 추가했다. 각 검출기와 트래커의 기하·점·원본 source clock은 변경하지 않는다. tracker는 여전히 main과 정확한 roof front/rear source가 모두 일치하는 원본 묶음만 사용한다. 미래·과거·불일치 source, 잘못된 ACK, 두 작업자 정체와 timeout 복구 검사를 포함한 집중135검사와2패키지 빌드를 통과했다. 새 source/profile은 `d78-pipeline-source-profile-before-actual.tar.gz`, 시험 XML은 `d78-pipeline-focused-regression-r2.xml`, 빌드는 `d78-build-r2.log`다.

D78 실행은 기존 D77과 동일한 SHM64MiB primary/UDP212992 요청 fallback 프로필을 명시한다. 실제 완결 추월·복귀·NORMAL3초, 반복·추종·정적 회귀 및 최종 선정검사가 모두 통과하기 전 완료로 변경하지 않는다. 이전 v61/A/B/C 소스·프로필 및 좌표 변환 인증 대상은 보존한다.


D78 마감 체크포인트에서 선정780검사(오류·실패0,216.57초)와2패키지 빌드를 통과했다. 실제 D78 추월은0이며, 단위 회귀를 실제 MORAI 완료로 합산하지 않는다. 최종 비활성 실측은 READY/DISABLED/MATCHED·센서ready·source age0.138064초·가속0·실제 브레이크0.65·Ctrl 발행자1·실제 정지다. 연속 raw 고유source는 main39·roof26·IMU117·GPS20이고 각 발행자는1이다. 과거 DISARMED source timeout0.616302초의 last_hold_event는 삭제하지 않았다. 원래 Ego만 존재하며 기준 좌표 변환 파일·센서SHA·측량지도SHA가 일치한다.

작은 Git 증거 인덱스는 `docs/validation/s4_d_d78_checkpoint_evidence.json`, 현재 실측은 결과 루트의 `d78-final-disabled-live-state-r1.json`이다.780검사의 실제 명령·XML·로그, 원본 실패 분석·보존 영수증·소스/프로필 묶음의 SHA를 연결한다. 호스트8MiB 변경은 아직 적용되지 않았으며 `d78-host-buffer-comparison-preparation-r1.json`은 제안된 비교 명령·실제 소켓 요구16MiB·안전한 정지/교체/검증 순서를 보존한다. 이는 D 완료 커밋이 아니다.
