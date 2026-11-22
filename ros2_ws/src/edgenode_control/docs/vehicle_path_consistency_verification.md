# MORAI 차량 모델과 K-City 경로 정합성 검증

근거: `local_data/drive_diagnostics/20261108T005044_673294Z`의 원본 명령,
EgoVehicleStatus, IMU, 글로벌/로컬 Path, 동일 주기 Control 진단 및 실행 파라미터.
분석 산출물: `local_data/drive_diagnostics/vehicle_path_consistency_20261108/full_validation/identification.json`.
이번 작업은 오프라인 검증 도구·테스트·문서만 추가했다. 운영 알고리즘/파라미터,
지도, 경로, 후보 기본 비활성 상태는 변경하지 않았다. 주행 활성화/노드 재시작도 없었다.

## 중요한 구분

**24.5°는 확인된 물리 최대각이 아니라 소프트웨어 명령 제한0.7에 대응하는 관측각이다.**
따라서 관측 궤적 반경6.65m를 차량의 물리적 최소 회전반경으로 확정할 수 없다.
기존 `configured_min_radius_m` 등의 수치는 설정 모델의 제한이며 VehicleSpec 측정값이 아니다.

|항목|확인 수준|
|---|---|
|wheelbase2.84m|Control 설정/소프트웨어 모델. 실제 차량 사양으로 독립 검증되지 않음|
|full-scale35°|설정 및 관측 범위에서의 선형 변환과 정합. full-scale 실제 도달은 미시험|
|command0.7→24.5°|실제 Ego 기록으로 확인|
|24.5°에서 궤적 반경 중앙6.652m|실측 v/\|yaw_rate\|. 순간 차체 기준점 반경이며 rear-axle 최소반경이 아님|
|현재 설정으로 계산한 제한 반경6.232m|tan(0.7×35°)/2.84의 역수. 설정 기반 추론|
|가정상35° full-scale 반경4.056m|2.84m가 맞다는 조건의 계산일 뿐. 제한 상향의 근거가 아님|

ROS2 `VehicleSpec.srv`는 요청 unique_id, 응답 wheel_base/max_steering/size/overhang을 갖는
조회 인터페이스다. 실제 `ros2 service list -t`에는 이 타입의 서버가 노출되지 않았다.
MORAI 관련 서비스나 차량 제어 서비스를 호출하지 않았다. 마운트된 Launcher의 제한된
설정 파일/차량 사양 파일 이름 검색으로도 읽을 수 있는 차량 사양을 확보하지 못했다.
따라서 실제 휠베이스·물리 최대각은 미확인으로 남긴다.

## 조향 변환과 응답

원본 command/Ego source stamp로 움직이는 TRACKING 구간4271개를 회귀했다.
관측 command 범위[-0.63120,+0.70000], wheel angle[-22.0922,+24.5000]도.

`Ego angle[deg] ≈ 34.989405 × front_steer + 0.001688`, RMSE0.07564도.
즉 현재 명령은 정규화값이며 rad/deg를 그대로 전달하는 형태가 아니다.
Pure Pursuit의 LEFT-positive 결과에 steering_sign=-1을 적용한 변환과 일치한다.
관측 범위의 명령 변환은 검증됐으나, 물리적 조향 한계나 full-scale 응답은 검증되지 않았다.

0~250ms 지연을10ms 간격으로 탐색했을 때 source-clock 기준 최저 오차는0ms였다.
이는 기계적 지연이0이라는 증명이 아니다. 시계 오프셋·프레임 갱신·샘플링이 포함되며,
이전10Hz 수신시각 근사 비교의50ms 수치도 실제 actuator time constant로 사용할 수 없다.
현재 자료만으로 PP 모델의0.12초 actuator 가정이 실제 MORAI와 같다고 확인할 수 없다.

151개 포화 TRACKING 샘플에서 PP demand는 절대0.7051~1.0이지만 최종명령은0.7로 잘린다.
이는 `steering_command.to_morai_front_steer`의 명시적인 clamp이며, 실제 휠이 반대로
회전하거나 명령을 전혀 따라가지 못한 상황이 아니다. 문제 우회전의3.5초 포화도 여기에 해당한다.

## Pure Pursuit 차량 모델과 위치 기준점

`delta=atan(wheelbase×curvature)` 및 정규화 계산은 지정된 모델에 대해 동작한다.
기존 기록 명령 재현은 오차0으로 확인됐으나 이것은 계산 재현이지 물리 모델 검증은 아니다.
Localization은 GPS/EKF XY를 base_link pose로 내보내며 Control은 그 pose를 그대로 받는다.
조회한 구현에는 GPS 안테나/차체 기준점에서 rear axle로 옮기는 명시적인 보정이 없다.
실제 센서 장착점과 MORAI Ego.position의 기준점이 rear axle인지도 확인되지 않았다.

따라서 v/yaw_rate와 wheel angle에서 얻은 유효 휠베이스 중앙3.03m를 새 wheelbase로
채택하면 안 된다. 기준점, 과도응답, 슬립, 시각 정렬 영향과 실제 wheelbase를 분리해야 한다.
이번에는2.84m나 최대각을 변경하지 않았다.

## 문제 코너 기하 및 연속성

A219BS010649:14점,29.563m. 내부 최대 방향 변화25.338도.
원본 국소 곡률 추정0.215~0.239/m(반경약4.18~4.66m),
전체 경로 고정1m 재표본에서는 arc278~281m에0.227~0.297/m의 연속 초과가 있다.
샘플 방법에 따른 차이가 있으며 이 값들은 polyline 곡률의 근사치다.

링크 연결은 다음과 같다:

|연결|위치 틈|접선 방향 변화|
|---|---:|---:|
|A219BS010383→A219BS010649|0m|-5.321°|
|A219BS010649→A219BS010382|0m|-1.318°|

위치는 연속(C0)이지만 접선 연속(C1)·곡률 연속(C2) 경로는 아니다.
기록99~107초에서10번째마다 뽑은 로컬 경로점의 글로벌 선분까지 최대거리는
1.24e-13m(수치 정밀도 수준)다. 로컬 추출이 옆으로 경로를 새로 이동한 증거는 없으며,
원래 polyline의 꺾임이 로컬에도 남는다. 2m 간격 재표본은 곡률 연속 smoothing이 아니다.

확인된 직접 원인은 **현재 모델·명령 제한을 넘는 PP 요구가 clamp되고 원래 경로보다
큰 반경으로 움직인 것**이다. 모든 횡오차를 이 원인만으로 설명하거나 차량 물리 한계라고
확정하지는 않는다. 위치 기준점과 정확한 사양이 미확인이기 때문이다.

## 차선·주행 영역 데이터

원본 NGII에 B2_SURFACELINEMARK(PolyLineZ)1574개와
A3_DRIVEWAYSECTION(PolygonZ)6개가 있다. 그러나 문제 링크의 직접 경계 연결은0개다.
A3에는 링크 ID 필드가 없으며 해당 Polygon의 의미와 문제 코너 전체 주행 허용 영역인지
확인되지 않았다. Ego의 좌우 경계 거리 스칼라가 존재해도 미래 경로 전체의 corridor와
차량 swept footprint를 인증하지 못한다. 단순히 가까운 선이나 Polygon을 차선 경계로
간주하지 않았다. 지도와 경로를 이동시키지 않았다.

## 기존 도로망 우회 비교

실제 Dijkstra의 새 오프라인 인스턴스에서만 제외 링크를 설정해 비교했다.
현재 출발 링크와 경유지A119BS010245·목적지A119BS010208은 동일하게 유지했다.
운영 Dijkstra/지도 파일은 수정하지 않았다.

|경로|XY 길이|판정|
|---|---:|---|
|기존|894.123m|arc278~281m에 지속 곡률 초과|
|649 제외,655로 진입|902.655m|다른 구간에도 지속 곡률 초과가 남음|
|649와655 제외,650으로 진입|1763.661m|역시 다른 구간에 지속 곡률 초과가 남음|

모든 후보의 링크 연결 틈은0m이고 실제 방향성 도로 연결만 사용했으나,
이 두 후보를 안전하게 추종 가능한 경로로 채택할 근거는 부족하다. 전체 도로망의 모든
우회 경로가 불가능하다는 증명도 아니다. 이번 두 후보는 운영/RViz에 발행하지 않았다.

## 경로 수정 또는 정지 방안

1. VehicleSpec/차량 모델 원본에서 wheelbase, 물리 max steer, 길이·폭·overhang,
   rear-axle/차체/GPS 기준점을 먼저 확인한다. 지금의 조향 제한 상향은 하지 않는다.
2. 차선/주행 가능 영역의 의미·좌표계와 차량 footprint를 검증한다.
3. 검증된 corridor 안에서 접선·곡률 연속 경로(clothoid/quintic 등)를 생성하고,
   곡률/곡률 변화율/차체 swept footprint 및 추종 여유를 검사한다.
4. corridor 안의 해가 없으면 검증된 기존 링크 우회 또는 진입 전 감속·정지를 선택한다.
   안전한 경로가 없는 상황에서 속도 저하만으로 기하 한계를 해결했다고 판단하지 않는다.

기존 비활성 곡률 정지 후보는 기록t98.251초,7.399m 전방의 한계 초과를 감지한다.
그러나 검사 거리의1.5m/s² 감속 가정과 명령브레이크0.8의 실제 제동 보증은 별도다.
이번에 기존 시간만료 정지의 실제 제동도 분석했다:

- 제동 직전 Ego 약7.555km/h.
- 목표0 후 명령 accel0/brake0.65/front_steer0.
- Planning 만료부터 제동 명령까지 source시각 차이약22.1ms.
- 제동 후0.2678초에0.5km/h 이하,속도 적분 이동거리약0.359m.
- 이후0.5초간 낮은 속도 유지 확인.

이는 한 차례 저속 시간만료 정지의 관측이며, 급코너·고속·후보브레이크0.8·시뮬레이터
상태가 달라지는 경우의 안전 정지를 보증하지 않는다. 새 시험은 실행하지 않았다.
기존2m/Watchdog/PID/코너 감속/주행 시간 제한 및 비활성 후보 설정을 유지한다.

## 수정과 검증

추가 파일은 tools/control/verify_vehicle_path_consistency.py,
test_verify_vehicle_path_consistency.py, 본 문서뿐이다. 차량 사양이 확인되지 않았으므로
운영 알고리즘을 바꾸지 않았다. ROS2 패키지 소스를 변경하지 않아 이번에는 재빌드가 필요 없다.
새 분석기와 기존 PP/조향 변환/곡률 보호/기하 회귀46 passed,111 subtests passed.
테스트는 ROS_DOMAIN_ID193/LOCALHOST_ONLY에서 수행했다.
코드 재현 명령(주행 명령을 보내지 않음):

```bash
PYTHONPATH=ros2_ws/src/edgenode_planning python3 -B tools/control/verify_vehicle_path_consistency.py \
  local_data/drive_diagnostics/20261108T005044_673294Z \
  --mgeo-dir local_data/kcity_mgeo --output local_data/drive_diagnostics/<새_분석_폴더>
```
