# 실제 법선 교점 지지 분석과 MORAI 카메라 수신 복구

2026-11-10, planning 유지. 새 검출 알고리즘·임계값 변경·차량 제어 연결·브랜치·푸시 없음. Localization/Planning/Control/APF에서 보존한 144개 파일 해시가 동일하다.

**14프레임은 현재 반대 경계 관측이 없고, 폭 source 페어에서는 공통 y 구간이 있어도 양쪽 법선이 반대 관측선에 닿지 않는다. 실제 가상선 생성은 계속 0건이다. 카메라는 Launcher 재실행·장애 잔여 프로세스 정리와 읽기 전용 지속 관찰 하에서 약 30Hz로 수신을 확인했다. 보정과 실제 미터 정합은 UNKNOWN이다.**

## 1. 프레임별 실제 관측과 법선 교점

기존 기록의 동일 SHA-256 원본 361장을 기존 파이프라인으로 재생했다. 검출 방법을 바꾸지 않고, 곡선 피팅에 실제 사용한 도색 ridge inlier 픽셀을 진단 출력에 보존했다. 관측 샘플·피팅 곡선·짧은 법선 벡터·ROI를 현재/source 영상 각각에 표시했다. 법선 화살표는 방향 표시이며 실제 차선 연장이 아니다.

결과는 `local_data/lane_intersection_review/final_observations/`의 `cases.json`, `frame_table.md`, `0014_current.jpg`, `0014_source.jpg` 등 28개 원해상도 오버레이에 있다. 각 프레임의 current/source 원본 경로·SHA, 지지 구간, 법선 방향, 피팅 잔차, ROI 접촉 및 유한 교점 수를 보존했다. index와 source index는 모두 **0부터 시작**한다. 기존 width source_frame_index는 1부터 시작하므로 표의 source index에 1을 더한 값이다.

| 현재 index | source index | source 왼쪽 y | source 오른쪽 y | source 공통 y | 현재 반대 관측 | 양쪽 법선 유효 교점 |
|---:|---:|---|---|---|---|---|
|14|13|212–287|215–284|215–284|없음|0 / 0|
|21|20|212–287|209–284|212–284|없음|0 / 0|
|77|76|212–287|215–284|215–284|없음|0 / 0|
|78|76|212–287|215–284|215–284|없음|0 / 0|
|115|114|212–287|215–284|215–284|없음|0 / 0|
|164|163|212–287|215–287|215–287|없음|0 / 0|
|166|163|212–287|215–287|215–287|없음|0 / 0|
|197|196|212–287|215–284|215–284|없음|0 / 0|
|257|256|212–287|209–284|212–284|없음|0 / 0|
|271|270|212–287|215–284|215–284|없음|0 / 0|
|295|294|212–287|233–287|233–287|없음|0 / 0|
|303|302|212–287|215–284|215–284|없음|0 / 0|
|320|319|212–287|209–284|212–284|없음|0 / 0|
|347|346|212–287|209–284|212–284|없음|0 / 0|

현재 14프레임의 왼쪽 관측 구간은 모두 y=212–287이며 오른쪽 검출은 없다. 따라서 **현재 양쪽 관측의 공통 구간은 없다.** 표의 공통 구간은 과거 폭을 측정한 source 페어의 관측이다. source 경계를 현재 관측으로 승격하지 않았다. 78과 166은 각각 더 오래된 source 76과 163을 사용한다.

source 페어의 공통 구간은 54–72px다. 295의 source는 오른쪽 관측이 y=233부터여서 더 짧다. 다른 프레임도 충분한 공통 y가 존재하지만 법선 교점은 없다. **같은 y의 관측 구간 중첩이 법선 교점을 보장하지 않는다.**

### 법선 방향과 원근 기하

픽셀 평면은 `(s,t)=(-image_y,-image_x)`다. 보정 BEV와 섞지 않았다. 법선은 단위 벡터이며 각 기준선 접선에 수직이다. source 13 예에서 영상상의 inward 법선 중앙 방향은 왼쪽 약 **(+.580,+.815)**, 오른쪽 약 **(-.536,+.844)**다. 두 법선 모두 아래쪽으로 향한다.

공통 관측 구간 안에서 증가하는 영상 y 방향의 좌/우 접선 벌어짐 중앙값은 source별 **110.75–112.46°**다. 이 원근 투영 형태에서는 기준선 법선이 반대쪽 유한 관측 polyline을 가로지르지 않는다. 법선 부호나 크기 오류는 확인되지 않았다. 보정된 노면의 물리적 법선과 이 영상 픽셀 법선을 동일시하지 않는다.

양쪽 모두 다음을 따로 계산했다.

- 현재 파이프라인이 출력한 **관측 범위 안의 피팅 polyline**과 기준선 법선의 양의 교점: 전부 0개.
- 같은 법선과 반대쪽 **실제 ridge 샘플의 연속 선분**의 양의 교점: 전부 0개. 결측 row 간격을 잇는 선분은 제외했다.
- 유한 관측선의 뒤쪽 방향 교점: 전부 0개.
- 참고용 선분 지지선의 수학적 교점은 뒤쪽 방향의 연장 영역에서만 나타난다. 이 값은 실제 경계·폭·가상선으로 채택하거나 렌더링하지 않았다. `extrapolation_accepted=false`다.

프레임별 차단 원인은 공통으로 **CURRENT_OPPOSITE_BOUNDARY_NOT_OBSERVED**와 **NO_POSITIVE_NORMAL_INTERSECTION_IN_SOURCE_OBSERVED_SUPPORT**다. 295는 반대쪽 source 지지가 더 짧다는 추가 특성이 있다. 같은 y 구간 부족만으로 14건을 설명하거나 다항식을 관측 밖으로 늘려 해결하지 않았다.

### ROI와 BEV의 영향

source ROI는 모두 x=0–640, y=206–326이다. 실제 선택된 ridge 샘플 중 ROI 경계 2px 이내에 놓이는 샘플은 0개였다. 최소 경계 여유는 왼쪽 6px, 오른쪽 3–27px다. 특히 관측 하단 284/287은 ROI 하단 326에 닿지 않는다. 따라서 이 관측 polyline의 끝이 ROI 경계에 직접 잘려 생긴 실패라는 근거는 없다.

ROI 밖에 이어지는 실제 도색의 정답 라벨은 없으므로 ROI가 전체 실제 차선 정보를 얼마나 제거했는지는 **UNKNOWN**이다. ROI를 넓히거나 관측 밖 fit을 연장한 결과를 정답으로 사용하지 않았다. 이번 14프레임은 UNCALIBRATED이고 metric BEV 투영이 수행되지 않아 **BEV 투영으로 소실된 샘플은 0개**다. 보정된 BEV를 적용하면 교점이 생긴다는 주장도 검증 전에는 하지 않는다.

### 피팅과 실제 차선 위치의 차이

source의 stabilized polynomial 대 실제 fitting inlier ridge 중심 RMS는 왼쪽 **.312–.412px**, 오른쪽 **.723–1.510px**였다. raw fit 잔차와 필터 후 잔차를 각각 기록했다. 실제 샘플 선분에 대해서도 교점이 없어서 현재 피팅만의 오차가 교점 실패를 설명한다는 근거는 부족하다.

이 잔차는 검출기가 선택한 밝은 도색 ridge와의 차이다. 독립적으로 라벨링한 실제 차선 경계 정답과의 오차는 아니다. 도색·노면 문자·외곽 표시의 의미와 실제 차선 위치 오차는 계속 UNKNOWN이다.

## 2. 가상선 생성 검증과 코드 변경

실제 유한 관측 구간에서 양의 법선 폭을 얻지 못했으므로 14프레임 모두 가상선 생성을 계속 차단한다. 폭 source 페어의 중심선 폭 이력이 VALID인 것과, 특정 기준선 법선 폭을 관측할 수 있다는 사실을 구분한다. 검증 임계값 **0.15 유지**, 유효 교점이 없을 때 폭/가상선/미터 좌표 fallback 없음.

새 검출기는 추가하지 않았다. `LaneCandidate.observed_samples_px`와 결과의 `observed_samples_px`, `fit_residual_rms_px`만 추가해 기존 fit의 입력 증거를 보존했다. 후보 선택·마스크·ROI·EDLines·기준선/폭 알고리즘을 바꾸지 않았다. 기존 archive 대비 최대 수치 차이는 center_x **2.27e-13px**, confidence **2.32e-14**로 부동소수 수준이며 검출 모드는 같다. 재생 비교의 1e-9 수치 허용치는 archive 수치 비교용이고 차선 검증의 0.15와 무관하다.

신규 `review_lane_intersections.py`와 테스트는 유한 선분, 뒤쪽 ray, 샘플 결측 구간을 구분한다. 선분 연장만으로 생기는 교점이 유효 관측 교점으로 계산되지 않는지 검사했다.

## 3. 카메라 설정 확인 범위

실제 ROS 입력은 `/camera/image/compressed`, frame_id=Camera-1의 전방 영상 640×480이다. bonnet이 보이는 실제 수신 원본 `transport_after_cleanup/camera.jpg`를 확인했다. 화면의 3인칭 Simulator spectator view와 구분했다.

| 항목 | 확인한 값 | 상태 |
|---|---|---|
| 영상 해상도 | 수신 640×480 | 실제 확인 |
| 저장 focalLengthpixel | 320 | 저장 설정 확인 |
| 저장 principalPoint | (320,240) | 저장 설정 확인 |
| fx=fy=320 | 저장 focal + 정사각 픽셀 가정 | **설정 기반 추정**, active renderer K 독립 검증 안 됨 |
| 저장 cameraFOV | 90° 단일 값 | 저장 설정 확인, FOV 축 미확인 |
| HFOV=90° / VFOV=73.74° | 핀홀·정사각 픽셀·저장 focal 적용 | **설정 기반 추정** |
| 저장 lensDistortion | [0,0,0] | 실제 왜곡 모델과 OpenCV 계수 대응 UNKNOWN |
| Camera-1 body→base 관계 | 위치 (1.850000024,0,.980000019)m, RPY≈(0,8.550001°,0) | 복구 후 영상 시각 TF 확인 |
| 실제 노면 기준 카메라 높이 | 미확보 | .98m는 base_link 상대 z이며 노면 높이 아님 |
| optical TF | 후보 두 프레임 없음 | 미확보 |
| 노면 기준점 | 독립적인 2D/3D 대응점 없음 | 거리 정확도/미터 보정 승인 불가 |

현재 저장 차량 프로필은 `morai_sensor_settings.json`으로 보존했다. 추정 내부 파라미터와 저장값은 수학적으로 일치하지만 실제 renderer와의 일치 여부는 별도 기준점 측정이 필요하다. 유효 K를 CameraInfo에서 얻었다고 보고하지 않는다. 복구 후 20초 기록에서도 CameraInfo 600개 전부 K/width/height가 0이었다.

최종 별도 5초 조사에서는 영상/CameraInfo 각각 **149개**, CameraInfo invalid **149개**, 영상 시각 map←base TF 조회 **149/149**였다. TF가 조금 늦게 도착하는 마지막 샘플을 확인하기 위해 영상 stamp를 고정한 뒤 .15초간 TF만 추가 수신한다. latest TF로 대체하지 않았다. CameraInfo stamp=0과 optical 부재, 독립 노면 기준점 부재로 보정/미터 승인은 계속 차단한다.

영상 수신 시각−stamp 중앙값 **3.406ms**, p95 **6.260ms**다. 최근접 IMU stamp 차이는 중앙값 2ms, p95 16ms다. 이는 실제 센서 취득 동기화 오차를 입증하는 측정이 아니다. Localization/local_path publisher는 현재 0개라 실제 미터 패스 정합도 UNKNOWN이다.

## 4. 실시간 수신 복구 과정과 남은 문제

### 확인한 환경

- 두 컨테이너 ROS_DOMAIN_ID=0, RMW=rmw_fastrtps_cpp, ROS_LOCALHOST_ONLY=0, network/IPC 모두 host.
- 카메라 native publisher는 `/MoraiSimNode`, BEST_EFFORT/VOLATILE이고 sensor_data 구독과 호환된다. 네이티브 publisher의 history/depth는 introspection에서 UNKNOWN/0으로 보고되어 임의 해석하지 않았다.
- `/clock` 수신/발행 없음, 진단 노드 use_sim_time=false. 복구된 영상 stamp는 증가하는 epoch 기반 값이다.
- 카메라 센서 활성화는 실제 영상 송신으로 확인했다. 저장 ros2NativeConfig도 활성화 상태다.
- `/ctrl_cmd` publisher 0, Localization/local_path publisher 0. 차량 주행 노드를 실행하지 않았다.

### 장애와 조치

초기에 Simulator 프로세스/DDS endpoint가 남아 있어도 실제 영상·IMU·ego 데이터가 없었다. 로그에는 native stacktrace와 UnityPlayer 경로가 있고 Vulkan Submissi 장애 잔여 프로세스가 남아 있었다. 처음의 창 조회는 window 목록 첫 항목만 읽었으므로 이후 전체 목록과 실제 화면을 재확인했다. 단순 토픽 캐시나 도메인 불일치만으로 중단을 설명할 수 없다.

기존 로그를 보존하고 Launcher 정상 경로로 Simulator만 재실행했다. 차량 제어 노드는 시작하지 않았다. 복구 직후 5초 151장, 이후 별도 정상 재실행에서 20초 **600장/약 30.01Hz** 수신을 확인했으나, 일시 구독 종료 후 native 장애가 다시 나타났다. 마지막 영상 stamp와 장애 로그 mtime 차이는 약 **.57초**였다. 구독 종료가 원인이라는 인과관계는 아직 확정하지 않는다. 창 포커스 시험은 데이터가 없는 재장애 구간이라 포커스가 원인이라는 결론을 내릴 수 없다.

OpenGL Core 직접 실행도 시험했다. Unity의 `-force-glcore`는 [공식 실행 옵션](https://docs.unity3d.com/2022.3/Documentation/Manual/PlayerCommandLineArguments.html)이며 실제 OpenGL 4.5 초기화는 됐지만, MORAI가 Launcher 실행을 요구하며 종료했다. 인증 흐름·바이너리·Launcher 실행파일을 패치하지 않았다. 최종 실행은 기존 Launcher의 기본 그래픽 경로다.

응답 없는 Simulator가 SIGTERM 후에도 남아 재실행을 막는 경우 해당 프로세스만 강제 종료했다. 별도로 이전 장애의 고아 Vulkan 프로세스 281/535가 각각 18/16개 소켓을 보유함을 확인하고 종료했다. 현재 정상 Simulator는 유지했다. 정확한 그래픽 드라이버/Unity/DDS 내부 원인은 vendor 수준의 추가 조사가 필요하다.

### 최종 수신 조건

`hold_camera_subscription.py`의 읽기 전용 `camera_reception_observer`를 먼저 켠 상태에서 정상 Launcher로 다시 실행하고 장애 잔여 소켓을 정리했다. 이 관찰 노드는 카메라/CameraInfo/IMU/GPS/LiDAR/ego를 구독하며 **명령 publisher·센서 설정 변경·자동 재시작 기능이 없다**. 첫 영상 1장과 최신 누적 카운터만 저장해 메모리를 무한히 쌓지 않는다.

이 조건에서 새 일시 구독으로 10초 **301장/30.04Hz**를 수신했고, 별도 calibration 구독 종료 후에도 다음 OpenCV 구독에서 수신했다. ego 속도 성분은 수치 잡음 수준, 위치 변화 최대 약 .12mm로 정차 상태를 유지했다. 센서 송신 복구는 확인했지만, 지속 관찰 노드의 효과와 고아 프로세스 정리 효과를 각각 분리한 장기 시험은 하지 않았다. native 장애의 영구 해결로 승인하지 않는다.

현재 관찰 노드만 수신 유지/원인 조사 목적으로 남겨 두었다. 현재 PID와 fresh 여부는 `receiver_hold/status.json`에 있다. 다른 검증 노드들은 종료했다. 관찰 노드 종료 후에도 안정적인지 아직 승인하지 않았으므로 이 조건을 숨기지 않는다. 기존 주행 시스템은 시작/수정하지 않았다.

최종 스냅샷에서는 카메라/CameraInfo 각각 **9,233개**, 마지막 영상 age **9.3ms**였고, 현재 Simulator 로그의 native stacktrace는 **0개**였다. 영상 수신은 약 5분 이상 이어졌으며 일시 검사 노드 종료 후에도 계속됐다. 관찰 노드는 컨테이너 내부 PID 3127이다. 고아 프로세스 두 개는 종료 후 defunct 상태로 남지만 실행 중인 송신 프로세스가 아니다. 스냅샷은 `receiver_hold_final_snapshot.json`으로 보존했다. 무기한 안정성이나 관찰 노드 없는 조건까지 검증한 것은 아니다.

## 5. 최종 검증 결과

- 기존 회귀와 관측 증거/유한 교점 테스트 **118 passed**.
- perception colcon build **1 package finished**. build/install/log는 `local_data/lane_intersection_review`로 분리했고 의존 패키지는 기존 install을 읽었다.
- 실제 원본 361장 분석: 단일 기준선 14개, 실제 가상선 성공 0개, UNKNOWN 유지.
- 복구 후 최종 OpenCV 10초 검사: **297장, 29.70장/초**, callback 중앙값 **20.06ms**, p95 **24.71ms**. JPEG debug/비교 baseline은 끄고 `/validation/*`로 격리했다.
- 정합 진단 **409건 전부 UNKNOWN / NO_MATCHING_VERIFIED_CALIBRATION**, 미터 출력 차단. heartbeat를 포함한 메시지 수이며 고유 영상 수가 아니다.
- `git diff --check` 통과, planning 유지, 보호 대상 144개 파일 변경 0개.

주요 산출물은 `local_data/lane_intersection_review/` 아래에 있다.

- `final_observations/{summary.json,cases.json,frame_table.md,*_current.jpg,*_source.jpg}`: 실제 프레임별 관측 근거.
- `Simulator_before.log`, `Simulator_second_failure.log`: 기존 native 장애 로그. 실패한 중간 구독도 별도 폴더에 남겼으며 최종 성공과 합치지 않았다.
- `transport_final/`: 정상 재실행 후 20초 600장 기록.
- `transport_after_cleanup/`: 지속 관찰+잔여 프로세스 정리 후 새 구독의 10초 301장 기록.
- `calibration_with_hold/`: 최종 영상 시각 TF·CameraInfo 조사.
- `live_with_hold/`: 최종 OpenCV 10초 성공 기록.
- `receiver_hold/`: 현재 읽기 전용 관찰 상태.
- `tests.log`, `build.log`, `preservation_result.json`: 검증 근거.

실제 가상선/미터 정합의 다음 선행 조건은 active renderer의 FOV 축·왜곡 모델·optical 축과 TF, 독립 노면 plane/높이 및 2D/3D 기준점이다. 현 관측의 픽셀 법선 실패를 기준 완화나 관측 밖 다항식으로 우회하지 않는다.
