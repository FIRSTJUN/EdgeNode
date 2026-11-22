# D100 시각 계측과 MORAI 원시 수신 장애

D는 미완료이며 E/F는 시작하지 않았다. D99의 실제 진입 중 source HOLD는 아직 해결되지 않았다. D100은 해당 원인을 구분하기 위한 명시적 진단이며 추월 알고리즘이나 안전 한도를 바꾸지 않는다.

`phase_d_timing_trace_file`의 기본값은 빈 문자열이다. D100 프로필에서만 별도 JSONL 기록을 선택한다. 입력 callback 전후, Planning·기존 NORMAL 보호·동적 판단·속도 계산, 실제 경로·목표속도·FSM 등 여섯 발행 지점의 ROS/source/단조 시각과 스레드를 기록한다. 원래 메시지 객체·반환값·예외를 전달하며 정지 명령은 진단 메타데이터 조회보다 먼저 발행한다. 파일 쓰기는 별도 스레드에서 하고 기존 기록 파일을 덮어쓰지 않는다. 이 계측은 여섯 발행자와 주요 계산 구간을 대상으로 하며 모든 DDS 발행 지점의 전수 계측은 아니다.

결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/d100_timing_trace_r1/`다. 고정 실행 지문은 `369b504792ad0275cde9ac4220c30225fc91048933f713a46168fce998752056`이며 `frozen-runtime-receipt.json`이 실제 고정 소스·설정·Launch·native 바이너리·묶음 SHA와 복원 명령을 연결한다. 지문은 로드 경로를 포함하므로 다른 디렉터리에 복원한 실행은 실제 지문을 다시 기록해야 한다.

| 확인 항목 | 결과 | 범위 |
|---|---|---|
| 선정 회귀검사 | 1,047개, 실패·오류 0, 171.723초, 실제 종료 코드 0 | D100 소스 검증 |
| 빌드 | 두 패키지 성공, 1.46초 | bringup·D 패키지 |
| 기존 센서·보정·native 파일 | 19개 SHA 유지 | 기준 파일 보존 |
| 단일 비활성 기동 | 기동했으나 원시 GPS·IMU·Ego 수신 0 | 정상 준비 실패 |
| actuator ACK 사전 검사 | 준비/ACK 조건 도달 실패 | ROS 명령의 실제 반영 성공으로 기록하지 않음 |
| 정지 90초·실제 추월 | 미실시 | 사전 조건 실패로 출발하지 않음 |

독립 원시 IMU DDS 관측기와 ROS 관측기의 1,800초 기록에서 원본 수신이 없었다. 처리 상태·heartbeat 메시지는 있었으나 이를 센서 원본 수신으로 계산하지 않는다. `timing-trace-startup-summary.json`에서 결합된 source를 가진 기록은 0개다. 오류 상태를 전달한 callback의 수와 실제 새 센서 source의 수는 구분한다.

## 계층별 원인과 현재 제한

D100 기동 시 현재 Wi-Fi는 `192.168.0.149`였고 새 Localization 프로세스도 같은 주소에 소켓을 열었다. 호스트에서 확인한 MORAI Simulator PID 1708105의 실제 UDP 소켓은 `192.168.0.51:57016`에 남아 있었다. `host-sockets-before-reconnect.txt`는 Ego 재연결 시도 뒤에도 남은 이전 주소를 기록한다. MORAI의 ROS2 화면은 연결됨으로 표시됐다. 따라서 화면의 연결 표시는 실제 원시 수신 증거가 아니다. 이전 주소의 소켓 잔류는 확인했지만, 전체 공백 중 MORAI 내부 발행과 실제 패킷 송신을 모두 관측한 것은 아니므로 과거 D99 주행 실패의 원인까지 소급해 확정하지 않는다.

현재 활성 센서 5개를 MORAI에서 별도 저장한 `edgenode_d100_fixed_sensors_20261122_before_ip_recovery.json`은 기준 `config/s4_d/user_fixed_sensors_20261120.json`과 바이트까지 같다. SHA256은 `d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5`다. 설치값·회전·모델·개수·토픽·주기 필드를 변경하지 않았다. 연결 복구를 위한 네트워크 연결 해제·재연결과 센서 구성 편집은 구분한다. 네트워크 Reset이나 센서 Load로 구성을 덮어쓰지 않았다.

이후 읽기 전용 정지 확인에서는 Wi-Fi가 다시 `192.168.0.51`로 바뀌었다. 주소의 시각별 변화를 보존하며, 주소 일치만으로 수신 복구를 선언하지 않는다. 호스트 화면의 포커스가 다른 창으로 이동해 명령 실행 전 검사가 자동 조작을 중단했다. 화면 조작의 동시 입력을 조율하는 동안 제어 스택을 추가 기동하지 않는다. 네트워크 연결 복구는 진행 중이며 모든 연결이 정상 복원됐다고 주장하지 않는다.

원시 수신이 없어 ROS의 fresh/stopped 판정만으로 실제 정지를 입증할 수 없다. `owned-stop-no-original-sensors-confirmed.json`은 비활성 서비스 ACK와 SDK의 실제 P단·브레이크·속도, 소유 PID 종료 및 제어 발행자 0개를 결합해 확인했다. 후속 `current-stopped-while-gui-coordination-pending.json`에서도 P단·브레이크 0.65·속도 약 0·제어 발행자 0개였다. SDK 상태는 복구와 감사에만 사용하며 Planning 입력으로 전달하지 않는다.

## 복구 후 재개 순서

먼저 현재 주소와 MORAI 실제 소켓·발견 상태를 확인하고, 설치값을 유지한 상태에서 원본 GPS·IMU·Ego·전후방 LiDAR의 새 source가 연속 도착하는지 확인한다. 프로그램 재시작이 필요하다면 현재 장면·센서 원본을 보존하고 같은 계정 환경을 복구한 뒤 활성 구성을 다시 비교한다. 실제 제동 ACK와 단일 제어 발행자, 정지 90초 최대 source 간격 0.35초 이하·READY 100%·새 HOLD 0을 통과하기 전 출발하지 않는다.

그 뒤 같은 실패 배치에서 D100 기록으로 새 입력 수신·반영·계산·발행 순서를 비교한다. D99는 독립 bag에 새 결합 입력이 도착했는데 실제 Planning은 이전 source를 사용해 age 0.605708초로 정지했다. 계산 병목, callback 대기, 발행 지연 중 무엇이 원인인지 아직 확정하지 않는다. 한도를 늘리거나 안전 검사를 삭제하지 않는다.

D의 동일 최종 코드·설정에서 3개 추월·복귀 배치, 기대 추종, 정적 Lane/Offset/자연 복귀 실주행 회귀와 최종 감사를 모두 통과해야 완료 커밋을 만든다. D 완료 후에만 사용 완료 자료를 정리하고 E→F→통합으로 이어간다. 미해결 D 원본은 보존하며 이번에는 추가 삭제하지 않았다. Git push는 사용자가 수행한다.

## 진단 실행 재현

다음은 개발 진단 명령이며 완료 인증 명령이 아니다. 실행 중인 제어 스택이 없고 실제 차량이 정지한 상태에서만 단일 기동한다. 원래 R1 기록은 덮어쓸 수 없으므로 새로운 출력 디렉터리와 프로필을 만든다. 기록 경로만 바꾸며 센서·안전 파라미터는 유지한다.

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export EDGENODE_D_FALLBACK_DDS_PROFILE=/workspace/config/s4_d/dds_udp_only_8m.xml
export PYTHONPATH=/workspace/local_data/s4_d_fixed_sensor_20261120/d100_timing_trace_r1/runtime:$PYTHONPATH
export D100_RESULT=/workspace/local_data/s4_d_fixed_sensor_20261120/d100_manual_$(date -u +%Y%m%dT%H%M%SZ)
mkdir "$D100_RESULT"
python3 - <<'PY'
import os, pathlib, yaml
root = pathlib.Path(os.environ['D100_RESULT'])
profile = yaml.safe_load(pathlib.Path('/workspace/config/s4_d/planning_timing_trace_d100.yaml').read_text())
params = next(iter(profile.values()))['ros__parameters']
params['phase_d_timing_trace_file'] = str(root / 'planning-stage-timing.jsonl')
with (root / 'planning.yaml').open('x') as stream:
    yaml.safe_dump(profile, stream, sort_keys=False)
PY
ros2 launch edgenode_bringup s4_d_overtake.launch.py \
  enable_drive:=false \
  planning_profile_file:="$D100_RESULT/planning.yaml" \
  tracking_profile_file:=/workspace/config/s4_d/tracking_source_association_d88.yaml \
  fallback_transport_profile_file:=/workspace/config/s4_d/dds_udp_only_8m.xml \
  perception_input_scheduling:=serialized_drain_fast_ground \
  planning_callback_scheduling:=serialized_priority_rpc \
  coordinated_reference_depth:=2 \
  native_support_bounds:=true \
  native_ground_neighbors:=true
```

R1에서 실제 사용한 전체 감독 명령·실행 환경·기동 인자는 `sequence-process.json`, `launch-d100-timing-trace-r1-disarmed.py`, `d100-timing-trace-r1-process.json`에 보존했다. `selected-regressions-command.json`과 종료 영수증이 회귀검사 실행을 연결한다. [증거 목록과 SHA](validation/s4_d_d100_checkpoint_evidence.json)를 함께 확인한다.
