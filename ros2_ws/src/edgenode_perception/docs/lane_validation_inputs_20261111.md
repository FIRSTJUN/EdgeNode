# MORAI native 장애와 실제 검증 입력 확보

2026-11-11, planning 유지. 새 브랜치·커밋·푸시 없음. MORAI/Bringup 재시작·종료 없음. 기존 관찰 노드 1개를 유지했다. OpenCV/BEV/EDLines/기준선·가상선/정합 알고리즘과 Localization/Planning/Control/APF를 변경하지 않았다. 이번 코드는 입력 확보·검토·감사 도구이며 차량 명령 publisher가 없다.

**반복 native 스택은 일치하는 debug 심볼로 Vulkan 이미지 풀/미사용 texture 회수 경로까지 좁혔다. 근본 유발 조건은 UNKNOWN이다. 원본 지도 좌표와 정확한 시각의 과거 영상·TF·실제 패스는 확보했지만, 검증된 지도–MORAI 등록과 사람이 확인한 동일 지점 픽셀 대응은 없어 보정/오프셋은 UNKNOWN이다.**

## 1. Native 장애 조사

### 현재 생존과 실제 송신을 구분

- Simulator PID 877과 Launcher PID 64가 존재한다. PID 1024는 `Vulkan Submissi` 이름의 child로 남아 있다. 프로세스 존재가 정상 렌더링/센서 송신을 뜻하지 않는다.
- DDS graph에는 `/MoraiSimNode`의 camera 및 CameraInfo publisher endpoint가 각각 1개 보인다(BEST_EFFORT/VOLATILE). 관찰 노드의 실제 카메라 카운터는 74,017에서 증가하지 않았다. 새 camera 관찰 노드를 만들지 않고 기존 status의 전후 카운터를 비교했다.
- 조사 중 camera_reception_observer는 1개다. 현재 local_path/Localization odometry/ctrl_cmd publisher는 0개다.
- 두 컨테이너는 Running=true, OOMKilled=false, RestartCount=0이다. 이는 컨테이너 수준 정보이며 모든 process/GPU 오류의 부재를 증명하지 않는다.

**현재 영상 중단은 Simulator 전체 process 종료와 동일하지 않다.** 프로세스와 DDS endpoint가 남아 있어도 실제 데이터가 중단되는 상태를 확인했다. 생존 검사만으로 카메라 수신 복구를 승인하면 안 된다.

### 시간 근거

| 기록 | 확인 값 |
|---|---|
| 마지막 영상 원본 stamp | 1794320513659000000ns |
| UTC | 2026-11-10 14:21:53.659 |
| KST | 2026-11-10 23:21:53.659 |
| 현재 원본 Player.log 마지막 기록 시각 | 2026-11-10 14:21:53.728789 UTC |
| 두 관측 시각 차이 | 약 69.79ms |
| 정확한 exception 발생 시각 | UNKNOWN |

영상 취득 stamp와 로그 최종 write time을 실제 예외 발생 시각으로 동일시하지 않는다. 이전 보관 로그의 파일 mtime은 복사 시각일 수 있어 장애 시각으로 사용하지 않았다. `failure_timeline.json`에 관측값과 해석 제한을 보존했다.

### 반복 스택의 심볼 해석

서로 다른 SHA의 native 로그 3개 모두 Unity 2020.3.6f1과 동일한 UnityPlayer 상대 offset 6개를 가진다. 설치된 UnityPlayer.so와 UnityPlayer_s.debug의 Build ID는 모두 **9a191979b7934a70**이다. 바이너리·심볼 SHA와 addr2line 출력을 보존했다.

```text
0xb4cae8  vk::ImagePool::ProcessFrontImage(bool, unsigned int, unsigned long)
0xb3e9d5  vk::Texture::FreeUnusedPoolImagesImmediate(unsigned long, unsigned int)
0xb3dfff  GfxDeviceVK::FlushTexturePools_Internal(unsigned long)
0xb625aa  vk::TaskExecutor::HandleTaskStream()
0xb61df6  vk::TaskExecutor::ThreadEntry(void*)
0xefc2fa  Thread::RunThreadWrapper(void*)
```

공통으로 확인한 위치는 **Vulkan 이미지/texture pool 처리·회수 경로**다. 이 정보만으로 use-after-free, 드라이버 결함, 특정 ROS 구독 종료, VRAM 부족을 원인으로 확정하지 않는다. 정확한 signal/레지스터/core dump와 통제된 재현 자료가 아직 없다. 이번에는 재시작이나 renderer/드라이버/바이너리 변경을 하지 않았다.

### 시스템/컨테이너 로그

- 장애 구간을 포함한 UTC 12:40–14:30의 접근 가능한 kernel journal 171건에서 NVRM/Xid/GPU/segfault/OOM/Simulator/Vulkan/nvidia 관련 패턴은 0건이었다. 관련 kernel 오류가 반드시 없었다는 결론은 아니다.
- dmesg 직접 조회는 권한 부족, coredumpctl은 설치되지 않아 dump 목록 확인 불가였다. 새 dump 생성이나 패키지 설치는 하지 않았다.
- `docker logs` 두 컨테이너 출력은 비어 있었으며, native stack은 Player.log에서 확인했다. stdout이 비었다는 사실을 무장애 근거로 사용하지 않았다.
- 현재 GPU 조회는 RTX 5080/driver 595.99.02, VRAM 6031/16303MiB였다. 사후 snapshot이므로 장애 당시 메모리 상태로 해석하지 않는다.

`native_audit/audit.json`, `native_audit/native_*.log`, `unity_symbolication.txt`, `kernel_window.jsonl`, `kernel_relevant.json`, `coredump_inventory.txt`에 근거를 남겼다. 공통 스택은 확인했지만 정확한 반복 유발 조건과 최종 근본 원인은 UNKNOWN이다.

## 2. 실제로 확보한 입력

### 원본 노면 지도

기존 global_info.json이 가리키는 NGII 원본에서 실제 좌표와 속성을 직접 읽었다.

| 레이어 | 형상 수 |
|---|---:|
| B2_SURFACELINEMARK | 1,574 |
| B3_SURFACEMARK | 301 |
| C4_SPEEDBUMP | 6 |
| 합계 | 1,881 |

원본 꼭짓점은 71,376개다. SHP/SHX/DBF/PRJ 구조·개수·원본 ID·유한 XYZ·UTM52N을 확인하고 모든 source hash를 보존했다. 원본 multipart와 Z를 유지하며 보간점·임의 기준점·합성 좌표를 만들지 않았다. Type/Kind는 원본 코드로 남겼으며 코드만으로 표식 의미를 확정하지 않았다.

예를 들어 원본 참조 `B2_SURFACELINEMARK/B219BS010411/0/44`의 좌표는 UTM52N **(302472.59695847856, 4123737.4659978, 28.547000885009766)m**다. 이 값은 실제 파일의 source 좌표이며, 현재 MORAI map/base의 승인된 노면 좌표가 아니다.

기존 Planning 지도는 `morai_alignment_verified=false`이고 Z 정책도 타원체고 유지/수직 정합 미검증이다. 검토 영역의 source Z는 약 28.32–28.55m인 반면 기록된 base TF의 map z는 약 -.317m다. 서로 다른 기준점/수직 datum을 동일시하거나 차이를 자동 높이 보정값으로 사용하지 않았다. 현 MORAI 맵 버전과의 XY/수직 등록 및 원본 정확도 자료가 추가로 필요하다.

### 정확한 영상 시각의 기록 묶음

기존 `ground_control_request.json`의 첫 영상은 TF buffer 범위 밖이었다. 이를 최신 TF로 대체하지 않고, 이미 보존된 captured_exact의 다음 실제 영상에서 두 변환을 동일 정수 ns 시각에 조회했다. TF는 오프라인 Buffer에만 적재했고 ROS로 재생하지 않았다.

- 원본 파일: captures/camera_0001.bin, bytes를 그대로 reference_camera.jpg로 보존.
- stamp: **1794239422125000000ns**, UTC 2026-11-09 15:50:22.125 / KST 2026-11-10 00:50:22.125.
- 해상도/frame: 640×480, Camera-1.
- image SHA-256: `1046421e968b14df4c931bc6a40aac20a19ba3040eb3c1ae0afd68e9688c8e29`.
- 같은 시각의 map←base_link 및 base_link←Camera-1 body TF를 보존. Body TF를 optical TF로 간주하지 않았다.
- 실제 `/planning/local_path` 원본 기록 **22 poses**도 확보. path stamp는 1794239422105328844ns로 영상보다 **19.671156ms 이전**이다. 원본 header/poses를 변경하지 않았다.

이는 **과거의 실제 기록**이며 현재의 실시간 입력이 아니다. 현재 path 부재를 이 과거 경로로 대체하거나 ROS에 발행하지 않았다. 정확한 시각 TF는 기록 표본에 대한 tf2 보간 결과이며, 최신 TF나 새 임의 pose를 사용하지 않는다.

## 3. 같은 물리적 기준점을 확보하는 방법 구현

`tools/perception/GROUND_CONTROL_WORKFLOW.md`에 운영 절차를 정리했다.

- `ground_control_workflow.py catalogue`: 원본 source point ID/XYZ·속성·해시를 목록화한다.
- `prepare_ground_reference.py`: 원본 bytes/hash, 정확한 시각의 TF, 존재하는 실제 path만 묶는다. 경로가 없거나 헤더/frame/time이 맞지 않으면 새 경로를 만들지 않는다.
- `review_ground_candidates.py`: 원본 영상과 지도 후보를 나란히 표시한다. 기존 Planning XY offset은 검토 viewport에만 사용하고 UNVERIFIED로 표시한다. 카메라에 가상 랜드마크를 투영하거나 자동 픽셀 대응을 만들지 않는다.
- `annotate_ground_point.py` 또는 `ground_control_workflow.py label`: 운영자가 실제로 식별한 source ID와 **원본 영상 픽셀**을 물리적 의미·검토자·관측 시각·pixel/source 불확실성과 함께 기록한다. 불확실성에 기본값은 없다. 기본 reviewed=false이며 실제 확인 후에만 명시적으로 reviewed를 지정한다.
- `ground_control_workflow.py export`: 독립적인 XYZ 지도 등록, 수직 datum, source 버전/hash, 영상/hash/time, 동일 지점 검토, 유한 불확실성, 중복·공간 분포를 검사한다. 이를 통과할 때만 source→map→동일 시각 base 좌표를 계산한다. 성공해도 카메라 보정 승인을 자동으로 만들지 않는다.

원본 선의 중간 digitization vertex가 영상에서 식별 가능한 실제 점이라는 보장은 없다. 지점의 물리적 의미를 확인해야 하며 방지턱 상단 등 공통 노면 평면 밖의 점도 구분해야 한다. 지도–MORAI 등록은 현재 카메라 후보에 맞게 높이를 조절하는 방식으로 얻지 않는다. 단순 플래그 변경은 독립 검증의 근거가 아니다.

현재 자료에는 사람이 확인한 대응점이 없어 correspondences.json은 비어 있다. registration.json도 미검증/null 상태로 유지했다. **승인된 2D↔3D 노면 대응점은 0개**이며, source 후보 71,376개를 보정 기준점 수로 보고하지 않는다. GUI는 수동 입력용으로 구현했으며 이번 작업에서 정답 클릭/자동 UI 측정을 수행하지 않았다. 입력 검증과 CLI는 테스트했다.

## 4. 보정과 로컬 패스 조건부 검증

`validate_ground_reference.py`는 기존 GroundBEV를 재사용한다. 검증된 artifact와 독립 검토된 기준점이 들어오면 기준점 재투영 px 오차, 역복원 좌표/거리별 노면 오차를 계산한다. 실제 시각 optical TF witness가 있으면 외부 파라미터도 대조한다. 검증 범위 밖의 점을 허용하도록 기존 grid/plane 조건을 넓히지 않는다.

현재 실제 자료로 실행한 결과:

| 결과 | 상태 |
|---|---|
| 지도 후보 source XYZ | 확보 |
| 동일 시각 영상/두 body-map TF | 과거 기록으로 확보 |
| 실제 로컬 패스 | 과거 기록 22 poses 확보, 현재 publisher 없음 |
| 독립 지도–MORAI XYZ 등록/수직 기준 | 미확보 |
| 확인된 물리적 지점/픽셀 대응 | 0개 |
| 재투영/거리별 노면 오차 | UNKNOWN/null |
| optical 축·자세 정합 | UNKNOWN |
| 차선폭 오차 | UNKNOWN — 같은 단면의 양쪽 차선 경계 독립 측정도 없음 |
| 유효 운영 거리 | UNKNOWN — 검토 viewport 60m를 유효 관측 거리로 쓰지 않음 |
| 실제 횡방향 오프셋 | UNKNOWN — 보정 미검증. 새 경로 생성 없음 |

`ground_controls.json`과 `calibration_validation.json`은 UNKNOWN과 missing 항목을 명시한다. calibration_approval_changed=false다. 기존 단일 기준선/가상선/정합 코드를 우회하거나 threshold를 낮추지 않았다. 현재 카메라가 중단되어 새 실시간 속도/정확도 수치는 측정하지 않았다.

## 5. 테스트·빌드 및 보존

기존 126개 회귀와 신규 15개 입력 검증을 포함해 **141 passed**. 원본 Z/multipart 보존, 잘못된 SHX/record, 미검증 수직/지도 등록, 영상/시간/원본 버전 불일치, 누락·거짓 불확실성, 중복/분포 부족, 비강체 행렬, 실제 경로 부재·원본 헤더 불일치, 미검증 카메라 출력 차단 및 기존 합성 카메라 잔차를 확인했다. 마지막 시각 검사 보강 후 신규 15개를 다시 통과했고 원본 path 헤더/영상 시각 연결도 재확인했다.

도구 문법 검사와 perception colcon build **1 package finished**. build/install/log는 별도 출력 디렉터리로 분리했다. 보호 대상 144개 파일 변경 0개, 기존 검출/BEV/정합 모듈 변경 없음. 신규 코드와 문서는 입력 자료 준비용이다. 차량 명령·경로를 발행하지 않았다.

주요 산출물은 `local_data/lane_input_evidence_20261111/` 아래에 있다.

- native_audit/, unity_symbolication.txt, failure_timeline.json, kernel_relevant.json: 장애 근거.
- surface_catalogue.json: 실제 원본 표식 형상/좌표/출처.
- reference_bundle/: 원본 영상·정확한 시각 TF·실제 과거 path, 빈 수동 대응점 및 미검증 등록 양식.
- candidate_review/review_sheet.jpg, candidates.json: 사람이 검토할 원본 지도 후보.
- ground_controls.json, calibration_validation.json: 현재 UNKNOWN 차단 결과.
- tests.log, build.log, preservation_result.json: 검증·보존 결과.

남은 핵심 자료는 독립적인 지도–MORAI 수직/XY 등록, 가까운/중간/먼 거리와 좌우에 분포한 같은 물리적 지점의 픽셀 대응과 불확실성, 검증된 광학축/왜곡/노면 plane, native 장애의 signal/core 및 통제된 재현 자료다. 이것들이 확보되기 전에는 실제 정확도나 미터 오프셋을 임의로 작성하지 않는다.
