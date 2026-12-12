# 사용 완료 실험 원본 정리 — 2026-11-22

## 2026-11-29 A~F 완료 후 프로젝트 최소화

Phase F 완료 커밋 `29a218d` 이후 현재 실행 의존성을 기준으로 과거 rosbag,
ray/CDR, 중복 samples/Global Path 사본, 임시 복원 자료, 로그와 디버그 프레임을
삭제했다. `local_data`는 약 186GB에서 약 90MB로 축소했다. 원시 자료는 로컬에서
복구할 수 없으며 완료 결과는 커밋된 `docs/validation/` 요약으로 보존한다.

실행에 필요한 `kcity_mgeo`, `kcity_hdmap`, `kcity_routes`, `map_original`,
`surveyed-roads-v37.json`, v61 최소 재현 묶음과 F r143/r144 결과는 유지했다.
고정 센서 런타임 설정 `config/s4_d/user_fixed_sensors_20261120.json`도 유지한다.
사용자 MORAI 저장 `new_sonata.json`은 컨테이너 작업공간에서 발견되지 않았으므로
호스트 원본을 건드리지 않았으며 별도 보존 확인이 필요하다.

추가로 root 소유 D83 압축 원본 약 11.8MB는 관리자 비밀번호가 없어 남아 있다.
그 외 별도 `rosbags` Git/LFS 캐시, `logs`, `debug_frames`, ROS root log는
삭제했다. 아래 과거 영수증 경로는 당시 작업의 역사 기록이며 현재 파일이
존재하거나 원시 재생이 가능하다는 뜻이 아니다.

## 2026-11-29 기본 주행 안정화 일시 중단 체크포인트

Phase F 완료 커밋 `29a218d`를 기준으로 A~F 기능을 보존하면서 프로젝트 정리와
기본 주행 안정화를 진행했다. 일반 주행 60km/h, 급커브 30km/h, 정적 장애물
회피 20km/h, F 동적 차량 추월 30km/h를 활성 통합 설정의 목표값으로 정리했다.
일반 주행에 남아 있던 과거 시험용 저속 프로필과 중복 실행기·감독/감사 도구는
제거했다. 안전 상태에 한정된 HOLD·proved-prefix 감속과 Phase E road-offset
fallback 10km/h는 제거하지 않았다. 마지막 값은 일반 주행 제한이 아니며 정적
회피 20km/h 실주행 검증 전까지 유지한 미완료 항목이다.

장애물 없는 기본 곡선의 false stop 개선으로 정상 주행의 B2 도색 경계는 진단
판정으로 분리하고 C3 물리 경계와 도로 containment hard gate는 유지했다. 고정
C3 구조물은 pin된 surveyed artifact와 현재 source의 원시 조각으로만 식별하고,
현재 원시 충돌 형상은 그대로 보존하면서 동일 구조물의 누적 static history만
중복 제거하도록 했다. 음영 섬 상단 센서 jitter는 기존 0.25m 장애물 margin
안에서 centroid와 조각 조건을 동일하게 맞췄다. MOVING/STATIC, velocity-valid,
actor 이력, 현재 source 불일치 및 support 밖 형상은 계속 기존 fail-closed 경로를
사용한다. 이 상태에서 집중 검사 45개와 `edgenode_planning`,
`edgenode_dynamic_overtake`, `edgenode_bringup` 세 패키지 빌드가 통과했으며,
이번 일시 중단 요청 뒤에는 추가 빌드·검사·실주행을 수행하지 않았다.

기본 주행 안정화는 아직 완료되지 않았다. A102의 `A219BS010111` 부근에서
센서 HOLD 복구 직후 `D_FOLLOW_NORMAL_BODY_OR_REFERENCE_COLLISION`이 재발했다.
실제 현재 raw와 reference clearance는 안전했지만 SceneMemory가 새
`missed=True`, `motion=UNKNOWN`, `velocity_valid=False` 트랙을 4.93x2.12m
passenger prior로 팽창시키는 경로를 재현했다. 다음 재개점은 현재 exact
pinned-island raw proof가 있고 같은 island의 raw 조각이 2개 이상이거나 이전
raw-only 증명이 있을 때에만 padded raw union을 유지하는 것이다. MOVING/STATIC,
velocity/actor 이력, 현재 proof 부재, malformed 형상 또는 0.25m support 밖은
반드시 기존 passenger projection을 유지한다. 이 후속 수정은 아직 구현·빌드·
실주행하지 않았다.

재개 시 위 missed-UNKNOWN 최소 수정부터 적용하고 A102 구간을 다시 통과한 뒤,
18개 경유지 전체 경로에서 직선 60km/h 가속, 급커브/S자 30km/h 감속, 곡선 후
60km/h 복귀와 목적지 자동 정지를 반복 확인한다. 전체 경로 반복 완주와 영구
`/etc/sysctl.d` DDS 수신 버퍼 설정은 미완료다. 런타임 `rmem_max`는 8MiB였지만
영구 호스트 설정은 관리자 승인 전 적용하지 않았다.

일시 중단 시 센서 Wi-Fi `192.168.0.149`와 DDS를 복구한 뒤 정상 parameter
서비스로 `enable_drive=false`를 적용했다. `DISABLED`, 실제 차량 속도 약
0m/s, 실제 브레이크 0.8, 제어 명령 속도 0·브레이크 0.8을 확인하고 에이전트가
기동한 단일 ROS2 launch와 자식 노드만 정상 종료했다. 사용자 MORAI
Launcher/Simulator는 종료하거나 재시작하지 않았다. 최신 사용자 지시에 따라
`local_data` 90MB 상태에서 추가 데이터 삭제·백업을 중단했으며, 이 체크포인트는
`s4-finish`에 커밋·Push한다.

사용자는 성공·실패 모두 분석이 끝난 rosbag·압축본·ray/CDR·임시 복원본을 실제 삭제하도록 정책을 변경했다. 코드·ROS 패키지·Python/C++·YAML/Launch·센서 고정값·지도/Global Path·모델/실행 리소스·완료 커밋·최종 JSON/안전 감사/성능·테스트/빌드·실제 실행 명령은 유지한다. 미해결 D85 분석과 수정 검증에 필요한 원본은 현재 정리 대상에서 제외했다.

첫 정리는 완료 v61/A/B/C 네 실험 루트의 bag만 대상으로 했다. 완료 커밋, 종료 metadata, 성공 또는 terminal error, rosbag exit0, 최종 보고서/색인 SHA, 소스 파일 미사용을 확인했다. 파일별 절대 경로·크기·inode·mtime을 기록한 명시 목록 외에는 삭제하지 않았다. 다른 사용자 데이터·NAS·프로젝트 외부 파일·D 원본을 삭제하지 않았다. 삭제 보호4검사가 통과했다.

영구 기록은 `/workspace/local_data/experiment_retirement_20261122/`의 `completed-baselines-plan-r2.json`, `completed-baselines-deletion-receipt-r2.json`, 같은 접두사의 `.deleted.jsonl`, `retirement-guards-r1.xml`이다. 종료 bag304개 데이터 파일156,807,188,480바이트를 실제 삭제했다. 관측된 여유 증가량은156,806,230,016바이트이며 정리 직후 실제 여유164,370,923,520바이트(약153.1GiB)다. 삭제 전 여유는7,564,693,504바이트였다. `df -h`/`du -sh` 전후 결과를 같은 폴더에 연결한다.

각 bag의 `RAW_DATA_RETIRED.json`과 최종 패키지의 `raw-data-availability-20261122.json`은 원본 부재를 명시한다. 기존 evidence-index의 bag SHA와 경로는 당시 결과의 역사적 기록이다. 현재 그 bag을 직접 재생하거나 센서 원본으로 다시 검증할 수 있다고 해석하지 않는다. 기존 완료 알고리즘의 실제 재현은 보존된 코드·설정·지도와 MORAI의 새 센서 입력으로 수행한다. 보고서 원래 수치·완료 커밋은 그대로이며 원본 부재 주석만 추가했다.

D 완료 후 분석이 끝난 A~D의 나머지 대용량 원본도 같은 조건으로 정리한다. E와F 역시 분석·수정 재검증 종료 뒤 목록을 기록하고 원본을 삭제한다. 현재 기록기/분석기에서 쓰는 파일과 판정 미확정 시험의 유일 원본은 삭제하지 않는다. Git push는 사용자가 수행한다.

## 이전 정적 실험 추가 정리

MORAI 로그인 대기 중 이전 정적 S4 다섯 프로젝트 루트를 추가 점검했다. v61 완료 커밋의 현재 이력 포함, 최종 보고서·결과 색인, 각 시험 종료 metadata와 성공/실패 요약, 실행 코드의 원시 bag 비의존, 현재 열린 파일 부재를 확인했다. `s4_followup_20261118`, `s4_integrated_lattice_20261117`, `s4_live_validation_20261117`, `s4_resume_20261117_2128`, `s4_static_integrated_validation_20261118` 안의 명시175개 bag 데이터 파일만 삭제했다. 압축본을 남기는 방식이 아니며 목록의 `.db3.zst` 등 실제 원본 표현을 제거했다. 코드·지도·센서·모델·경로·결과 JSON/JSONL·로그·그림·소스 묶음은 유지했다. 미해결 D 원본은 제외했다.

추가 삭제량은37,657,185,872바이트, 실제 여유 증가37,657,149,440바이트다. 직후 남은 공간은150,181,519,360바이트(약139.9GiB, `df`140G)다. 앞선 완료 버전 정리를 합한 삭제 데이터 파일은479개, 논리 삭제량194,464,374,352바이트다. 새 삭제 보호9검사가 통과했다. 두 이전 자료는 종료·판정 또는 명시 bag 구조 근거가 부족해 보호했다: `s4_live_validation_20261117/baseline_bag`, `s4_static_integrated_validation_20261118/final_v12_static10/multi_lane10/bag`. 이를 삭제 완료로 집계하지 않는다.

영수증은 같은 정리 루트의 `legacy-static-closed-bags-plan-r2.json`, `legacy-static-closed-bags-deletion-receipt-r2.json`, 대응 `.deleted.jsonl`, `legacy-static-retirement-guards-r1.xml`과 `legacy-static-before/after-df/du` 기록이다. 각 삭제 bag에 `RAW_DATA_RETIRED.json`, 각 루트에 `raw-data-availability-20261122.json`을 남겼다. 해당 원본의 직접 재생·원본 재검증은 불가능하며 과거 보고서의 원본 경로·SHA는 역사적 기록으로만 해석한다. 사용자가 실제 MORAI로 실행하는 데 필요한 리소스는 삭제하지 않았다.

## 2026-11-23 명시 승인에 따른 이전 D 사용 완료 자료 정리

사용자가 분석·검증이 끝난 성공/실패 시험의 bag·ray/CDR 원본과 압축본 삭제, 미해결 D 유일 원본의 전체 SHA/크기 검증 후 무손실 표현 교체를 명시 승인했다. 미해결 데이터 자체 삭제, 실행 중인 파일, 코드·설정·Launch·센서·지도·Global Route·모델·Git·결과 JSON·최종 보고서 및 프로젝트 외부 파일은 승인 범위에서 제외한다. 이전 D 원본 일괄 보류와2026-11-22의 교체 승인 대기는 이 새 승인 범위에서만 변경된다.

먼저 고정 센서 실험 루트의 D39~D77 중 종료·장면 복원·최종 정지·bag 종료0·감사/분석 JSON이 모두 있는20개 시험을 개별 선정했다. 현재 소스·설정·시험에서 정확한 해당 원본 경로 참조0을 확인했고, 현재 D100 문제는 별도 R9/R11b/R12b 원본 및 영구 fixture로 재현돼 이 이전 데이터에 의존하지 않는다. 모든 D100 원본은 이 삭제 배치에서 제외했다. 파일별 경로·크기·device/inode·mtime과 보존 JSON·metadata·보고서 SHA를 계획에 기록하고 열린 FD/inode/mmap 부재를 확인했다. 현재 D·외부 경로·symlink·JSON/코드 보호4검사가 통과했다.

명시 바이너리9,893개를 실제 삭제했다. 논리 삭제량19,764,913,400바이트, 목록의 할당량19,795,202,048바이트(18.44GiB), 실제 관측 여유 증가19,791,044,608바이트다. 직후 여유24,075,714,560바이트(22.42GiB)를 확보했다. 보존 JSON·metadata·보고서 SHA를 삭제 후 다시 확인했고 각 시험과bag의 `RAW_DATA_RETIRED.json`에 원본 부재를 명시했다. ray CAS recipe와 과거 SHA는 역사적 참조이며 해당 삭제 데이터의 직접 재생 가능성을 의미하지 않는다. 원래 성공/실패 수치와 소스 묶음은 유지한다.

영구 목록·영수증은 `/workspace/local_data/experiment_retirement_20261123/`의 `user-authorization.json`, `analyzed-d-selection.json`, `analyzed-d-plan-r1.json`, `analyzed-d-deletion-receipt-r1.json`, 대응 `.deleted.jsonl`, `current-runtime-no-original-dependency.json`, `retirement-guards-r1.xml`이다. 삭제 범위는 고정 센서 프로젝트 루트의 명시된 pre-D78 직접 하위 시험과 bag/ray/CDR 바이너리로 한정한다. NAS·프로젝트 외부·지도/센서/모델·완료 코드·Git은 변경하지 않았다.

## 미해결 R8 원본의 무손실 표현 교체

`d100_source_ready_wakeup_20261122_r8/random_route_2026112206_01_r3/bag/bag_0.db3`는 데이터 자체를 삭제하지 않았다. 새 opt-in `--closed-failed-only --include-closed-d-nested`로 종료/무사용을 확인하고, 원본 전체16,820,432,896바이트와 SHA `c8fbb13cf63412c546335b9a9fb8a93fbf7990518e725ab07c87a9e0195aae99`를 압축 전 영수증에 저장했다. 최악의 비압축 크기와2.5GiB 여유를 수용하는지 입장 검사했다. gzip 전체 복원 스트림의 SHA·크기를 일치시킨 뒤 원본 SHA·inode/mtime·열린 파일 부재를 재확인했고 압축본·영수증·디렉터리를 fsync한 뒤 비압축 표현만 제거했다.

압축본은9,066,786,706바이트이며 SHA는 `34399f277bfca41f4cef34e67ed68c385d8ce8a27d9a641fe7be58b1c688c297`이다. 원래 summary·metadata·source·ray/CDR·실패 판정은 유지한다. `lossless-bag-preservation.json`의 `complete=true`와 복원 명령, `bag_0.db3.original-before-lossless.json`을 해당 trial에 보존한다. 압축 감독 세션은143으로 종료됐지만 분리된 실제 자기 압축 자식은 계속 실행해 정상 종료0·완료 영수증을 남겼다. 두 결과를 `r8-preservation-observed-completion.json`에 구분했으며, 감독 종료를 성공으로 바꿔 쓰지 않았다.

실제 새16.82GB SQLite 파일로 전체 복원·SHA/크기와252,998개 메시지·57개 토픽을 확인했다. 증거는 정리 루트의 `r8-full-file-restoration-verification.json`에 남겼다. 첫 사본 정리는 Python SQLite context 뒤에도 자기 연결 FD가 남아 삭제 보호가 작동했고 원본/검증 사본은 유지됐다. 해당 검증기 종료와 FD 해제를 확인한 뒤 사본과 영구 gzip의 전체 SHA를 다시 검증하고, 새로 만든 중복 검증 사본만 제거했다. 초기 실패 로그·영수증은 보존하고 최종 정리 성공은 별도 `r8-full-restore-copy-cleanup-r2.json`에 남겼다. 최종 여유31,812,452,352바이트(약29.63GiB)이며 임시 사본 생성/삭제16.82GB를 순확보 용량에 중복 합산하지 않는다. 중첩 opt-in·전체 복원·압축/복원 공간 부족·손상 시 원본 유지와 삭제/기록량 입장 관련21개 검사가 통과했다. 복원 명령도 전체 복원 크기와2.5GiB 여유가 부족하면 출력 생성 전에 중단한다.

## 기록 급증 원인과 다음 시험 입장

조사 시 고정 센서 D 실험 루트는273,423,212,544바이트(약254.65GiB)였다. R8의 긴 반복 기록만55.34GB, R9는17.71GB였으며, bag과독립 ray/CDR 원본 및 samples의 여러 최종 표현을 함께 보존한 누적이 주된 증가분이다. R9의 기존 FILE-zstd 결함에서 삭제가 거부된 SQLite 원본과 실패 압축 표현도 보존돼 있다. 안전 감사에 필요한 원본 source·주기·기록 항목을 축소하지 않았다.

`s4_d_recording_budget.py`는 동일 native capture의 닫힌 R11/R12b 실제 전체 기록량과 bag 시각 범위에서 최대 약49.72MB/s를 측정하고, 시험 최대 시간에 종료30초와 저장량1.5배 여유를 적용한다. 여기에2.5GiB 정지/봉인 여유와 최소8GiB 입장을 요구한다. 다음140초 상한 시험의 예상 기록량은12,678,977,667바이트, 최소 초기 여유는15,363,332,227바이트다. 각 새 시험의 실제 남은 공간과 예상 종료 후 여유를 JSON에 쓰고 부족하면 출발하지 않는다. 기존 실행 중2.5GiB 중단 보호와 정확 자기 PID/argv/start_ticks 확인은 유지한다. 이 추가 예측은 저장공간 입장이며 주행·센서·차체·신선도 안전 한도를 바꾸지 않는다.


## 2026-11-23 R20b 기록 후 추가 공간 확보

실제110초 실패 및 recorder 종료 지연의 닫힌122청크/100919메시지를 모두 보존한 뒤 여유12,603,703,296바이트가 남았다. 다음140초 감독의 보수적 필요15,565,008,931바이트보다 적어 추가 주행하지 않았다. 승인된 닫힌 D100 원본은 데이터 삭제 없이 gzip level1로 표현만 교체했다. 모두 원본 SHA/크기 기록→전체 해제 스트림 SHA/크기→실제 전체 SQLite 디스크 복원 SHA/크기·quick_check·메시지/토픽 수→모든FD닫힘→원본 재해시·inode/mtime 동일성→fsync 영수증·압축본 확정 후에만 비압축 표현과 직접 만든 검증 복원 사본을 제거했다. 코드·센서·map/route·모델·Git·결과JSON·보고서는 대상이 아니다.

| 닫힌 D100 원본 | 원본 바이트 | gzip 바이트 | 실제 복원 메시지/토픽 |
|---|---:|---:|---:|
| R6b | 5701505024 | 3136498050 | 83398/57 |
| R8 기존 고정 배치 | 7789506560 | 4289868043 | 116403/57 |
| R5 | 3132362752 | 1727197173 | 47505/57 |
| R4 | 3120574464 | 1717000359 | 46157/57 |

R6b 첫 검증의 SQLite context가 연결을 닫지 않아 자체 FD 검사에서 제거를 차단했다. 원본·압축 pending·실제 복원본은 유지됐다. 프로세스 종료 후 모든 FD가 닫힌 새 검증에서 원본/해제 스트림/실제 복원본 전체 해시와 무결성을 다시 확인한 뒤 교체했다. 원래 실패 로그도 보존했다. 각 trial의 `lossless-bag-preservation.json`과 `bag_0.db3.original-before-lossless.json`, `experiment_retirement_20261123/` 결과·과정 영수증이 실제 대상·전체 SHA·복원 명령을 연결한다.

추가로 R18 자체 SQLite 검증 사본2개135053312바이트만 분석 완료 중복 자료로 삭제했다. 닫힘·runtime 비의존성·R17b 원본 압축 청크와 전체 바이트 봉인을 실제 SHA로 재확인했고, R18 압축 stream·계약JSON·보고서는 유지했다. `analyzed-sqlite-copy-retirement-r1.json`이 두 대상과 복원 명령을 기록한다. 이후 여유21618065408바이트로20GiB를 충족했다. 새 시험마다 실제 잔량·예산을 다시 확인하며 압축/해시 작업을 실주행과 겹치지 않는다. 유일한 미검증 원본 데이터나 NAS·프로젝트 밖 자료를 삭제하지 않았다.


### 폐쇄 R7 원본 무손실 표현 교체 (R22 재시험 전)

승인된 `d100_queued_input_timeout_20261122_r7/d100_native_fixed_start5_npc25_k5_pass20_r7/bag/bag_0.db3`만 gzip level1로 교체했다. 원본1,315,774,464바이트, SHA256 `d616211ecd5e0a4f19ef697c7d32bcdfcc05b34eda405c9bd349159833f28ff0`; gzip721,728,892바이트. 전체 압축 해제 스트림 SHA/크기와 실제 디스크 복원본 전체 SHA/크기가 일치했고 SQLite quick_check,20,430메시지/57토픽 및 원본/복원본의 열린 FD 부재를 확인한 후 비압축 표현만 해제했다. 기존 실패 요약·JSON·복원 명령·검증 영수증 보존. 실행 로그 `local_data/experiment_retirement_20261123/preserve-r7-closed-original-r4.log`, 대상 내 `lossless-bag-preservation.json`. 순 확보594,045,572바이트, 이후 여유20,800,274,432바이트(약19.4GiB). 새 시험 입장 시 예상량과 종료 예비를 다시 확인한다.


### 폐쇄 정지90초 원시 상태 JSONL 3개 무손실 표현 교체

R21 `source_layers_r21_r2`, R22/R22b `source_layers_r22_r2`의 `perception-source-status.jsonl` 3개만 gzip으로 교체했다. 각 monitor_exit0·own스택종료/pub0·대상 FD부재를 확인했고 원본 전체 SHA/크기 기록, 전체 압축 해제 스트림과 실제 디스크 복원본의 SHA/크기 일치, 모든 JSON 행 파싱을 검증한 후 비압축 표현만 제거했다. 결과 JSON·90초 검증·원본 참조·아카이브·복원 명령·개별 영수증을 보존했다. 원본169,808,226바이트→압축32,007,384바이트, 순137,800,842바이트 확보. 총괄 `local_data/experiment_retirement_20261123/closed-stationary-jsonl-lossless-results-r1.json`, 복원기 `restore-verified-closed-jsonl.py`. 현재 미해결 실주행 bag/CDR/ray는 변경하지 않았다.


## 최신 정책 적용: 완료 R4·R5 원본과 압축본 실제 삭제

사용자 최신 지시는 사용 완료 데이터를 압축해 계속 보관하는 방식이 아니라 압축본까지 실제 삭제하는 것이다. 무손실 압축은 현재 미해결 D 재현·수정 검증에 필요한 원본의 임시 보존에만 사용하며, 필요성이 끝나면 그 압축본도 정리한다. 시험 종료 후 종료 상태·분석 및 수정 검증 완료·현재 코드/회귀 비의존성·JSON/보고서 보존·열린 FD/inode/mmap 부재를 확인하고 명시 목록과 영수증으로 삭제한다. 코드·패키지·Git·설정/Launch·고정 센서·지도/경로·모델·실행 리소스·최종 결과·프로젝트 외부/NAS는 대상이 아니다. 미해결 유일 원본·실행 중 파일은 유지한다.

이번에는 `d100_runtime_serialized_20261122_r4/d100_native_fixed_start5_npc25_k5_pass20_r4`와 `d100_original_ego_ingress_20261122_r5/d100_native_fixed_start5_npc25_k5_pass20_r5`의 닫힌 bag gzip과 ray/CDR 바이너리만 선정했다. R4의 Ego bracket 큐 실패는 독립 원본 replay로 분석됐으며 R5 실제60초에서 해당 HOLD 없이 수정 검증됐다. R5의 안전 진입 거부는 보존된 R6b prediction4개로 원래 판정을 정확 재현했고 더 낮은 가상 age에서도 거부함을 확인했다. 현재 D 소스·tools·config·R24 감독/회귀는 두 원본 루트를 참조하지 않는다. 두 trial의 원래 불합격 판정은 유지하며 D 합격으로 변경하지 않는다. 최신 R16~R24 미해결 원본과 재현 fixture는 보존했다.

6,047개 파일, 논리10,618,819,198바이트(9.89GiB)를 실제 삭제했다. 직전 여유21,491,646,464바이트(20.02GiB)에서 직후32,123,789,312바이트(29.92GiB)로 늘었으며 실제 관측 증가10,632,142,848바이트다. 보존 파일 SHA를 삭제 전후 대조했고 모든 목록 경로 부재를 확인했다. 각 trial/bag/ray 원본 디렉터리에 `RAW_DATA_RETIRED.json`을 남겼다. 이전 lossless 영수증·원본 SHA·복원 명령은 역사적 기록이며 이 두 trial의 압축본이 현재 복원 가능하다는 의미가 아니다.

정확한 경로·크기·SHA256·inode 목록은 `local_data/experiment_retirement_20261123/completed-r4-r5-delete-plan-r1.json`, 실제 삭제 영수증은 `completed-r4-r5-delete-receipt-r1.json`, 파일별 journal은 대응 `.deleted.jsonl`이다. 결과 JSON·보고서·실행 명령·소스 묶음은 유지했다. R24의140초 상한 기록 예측은15,909,888,513바이트, 종료 예비 포함 최소초기여유18,594,243,073바이트이며 실제32.1GB 여유로 출발 전 예산을 통과했다. 각 새 시험마다 잔량/예상량을 다시 확인한다.


R27 준비 중 R7 실제 HOLD 검증을 위해 직접 복원한 SQLite 분석 중복 사본1개1,315,774,464바이트도 사용 종료 후 실제 삭제했다. 원본gzip 전체SHA/크기와 사본 전체SHA/크기·SQLite quick_check/20,430메시지/57토픽·열린FD/inode/mmap 부재·최종 관측/시간/평가 JSON의 보존SHA를 확인했다. 원본gzip은 아직 필요한 데이터로서 유지하며, 이 임시 사본의 생성/삭제는 원본 순공간 회복량에 중복 합산하지 않는다. 영수증 `experiment_retirement_20261123/r7-completed-analysis-duplicate-deletion-r1.json`, 정확 경로/SHA 목록은 대응 plan/journal. 삭제 전23,368,458,240→후24,684,224,512바이트 여유. 미해결 R24/R25 원본은 보존했다.


R24 완료분석 raw 실제 삭제: 4,233개/5,002,890,111bytes(4.65930GiB). 삭제직전 20,588,814,336bytes→직후 25,598,205,952bytes, 실제free 증가 5,009,391,616bytes. R24 NORMAL-only worker/current-source 입장 분석은 R25/R27/R28 실제 ENTRY 및 R27/R28 HOLD로 해당 수정 검증이 끝났으며, fixed raw state 미래 전수 평가와 생산 oracle도 완료했다. 현재 R28 별개 source-slack/Planning 갱신 실패 원본은 유지한다. R24 strict6zero/종료/full-byte 봉인과 결과/원래sample/회귀fixture/보고서 SHA, 실제raw경로 비의존성, 열린FD·maps 부재를 확인했다. bag/ray 원본과 native압축본만 삭제하고 결과JSON·소스·설정·지도·모델은 보존했다. 계획 `local_data/experiment_retirement_20261123/completed-r24-delete-plan-r1.json`, 영수증 `local_data/experiment_retirement_20261123/completed-r24-delete-receipt-r1.json`, journal `/workspace/local_data/experiment_retirement_20261123/completed-r24-delete-receipt-r1.deleted.jsonl`. 복원 불가 RAW_DATA_RETIRED 표지를 trial/bag/ray에 남겼다.

이번 R4/R5와R24 실제 원본 삭제 합계는 15,621,709,309bytes(14.54885GiB),10,280파일이다. 분석용R7 임시SQLite 복사본1,315,774,464bytes 삭제는 같은 작업에서 생성·삭제해 순확보0이므로 원본 회수량과 중복 합산하지 않는다. 공간 증가의 주원인은 장기간 반복실패 시험에서 bag 원본/CDR와 독립ray를 모두 기록해 회차별 수GiB 누적된 것이다. 현재 시험 전 측정 상계62,391,720bytes/s와1.5배변동/종료예비2.5GiB·최소8GiB 입장 검사를 유지하며, 완료분석 데이터는 압축보관이 아닌 실제 삭제한다.


### 2026-11-23 완료 R27 원본 실제 삭제 및 정리 정책 재확인

완료된 자료는 압축 영구 보관 대신 실제 삭제한다. R27의 과대 미래경계 실패는 R29 실제 통과·복귀·NORMAL 및 안전6항목0으로 해당 원인 수정이 검증됐고 분석·fixture·결과 JSON·보고서를 보존했다. 종료·실제 정지·복원·recorder 봉인·원본 runtime 비의존성·열린 FD/inode/mmap 부재를 확인한 명시 목록1,305개만 삭제했다. 논리1,485,339,735바이트, 실제 여유19,347,111,936→20,834,803,712바이트(증가1,487,691,776). 정확 목록/SHA/영수증은 `local_data/experiment_retirement_20261123/completed-r27-delete-plan-r1.json`, `completed-r27-delete-receipt-r1.json`, 대응 `.deleted.jsonl`이다. 원래 실패 판정은 유지한다.

이번 R4/R5·R24·R27 정리는 합계11,585개,17,107,049,044바이트(15.93GiB) 원본·압축본을 실제 삭제했다. 각 배치 전후 여유와 실제 관측 증가를 `completed-r4-r5-r24-r27-actual-deletion-summary-r1.json`에 모았다. R7 분석용 복원 사본1,315,774,464바이트는 생성/삭제 순증0이므로 확보량에 중복 합산하지 않는다. 재시험 기록으로 이후 여유는 변하므로 매번 별도 입장 JSON을 적용한다.

추가 원인 조사에서 닫힌 세션의 `/tmp/edgenode_d_main_clouds` 약1.18GiB와 `/tmp/edgenode_d_raw_clouds` 약11.15GiB를 확인했다. 각 UUID 세션의 마지막6초 파일은 쓰는 동안만 정리돼 닫힌 세션의 꼬리가 남는다. 프로젝트 외부이므로 읽기 조사만 했고 삭제·이동하지 않았다. 현재 R17b/R29b 시각 정밀도 문제와 R29 후방 재진입 원본은 아직 검증 중이어서 삭제하지 않는다. 충분한 종료·수정 검증 증거 없이 추가 삭제하지 않는다. 기존 소스·지도/경로·센서·모델·최종 결과·Git과 NAS는 유지한다.


### 2026-11-23 R30 종료 후 실제 삭제 최종 집계

R6b의 NORMAL input-timeout 취소 누락과 실제 예측4개 분석은 완료됐으며, 후속 R29/R30 실제 연속 주행에서 새 HOLD0으로 해당 취소·갱신 동작을 확인했다. 옛 summary/실패감사·원본시각 trace·정확예측분석·무손실검증 영수증을 남기고 R6b의 불필요 bag gzip 및 ray/CDR 원본을 실제 삭제했다. R6b는 계속 원래 불합격이다. 또한 R30 후방 정지시험은 ID89/89·p95.2158m·안전6개0·원본CDR/IMU/전체바이트 봉인 확인 및 분석을 마쳐 시험 종료 직후 raw를 삭제했다. 동적/전방/required-ray 감사의 적용불가 false도 그대로 남기고 별도 측정범위 보고서로 설명했다. 이 회귀에서는 새 partial merger 발동0이므로 해당 raw는 현재 미해결 merger 재현이나 앞차 진입 분석의 유일 원본이 아니다. 현재 R29/R29b/R30 앞차 실패 원본은 모두 유지한다.

| 삭제 배치 | 파일 수 | 실제 삭제 바이트 | 정리 전 여유 GiB | 정리 후 여유 GiB |
|---|---:|---:|---:|---:|
| R4/R5 | 6,047 | 10,618,819,198 | 20.02 | 29.92 |
| R24 | 4,233 | 5,002,890,111 | 19.17 | 23.84 |
| R27 | 1,305 | 1,485,339,735 | 18.02 | 19.40 |
| R6b | 5,445 | 9,599,031,449 | 10.84 | 19.79 |
| R30 후방 정지 ID 회귀 | 1,129 | 1,325,357,078 | 19.79 | 21.02 |

합계 18,159개, 28,031,437,571바이트(26.11GiB)를 실제 삭제했다. 시험 기록이 배치 사이 추가돼 최초 대비 여유의 순증은 이 합계와 다르다. 마지막 정리 후 여유22,573,314,048바이트(21.02GiB)로 다음 시험 전20GiB 권고를 충족했다. 파일별 경로·SHA/device/inode/mtime·열린 FD/mmap 확인·정확 삭제 journal은 각 `completed-*-delete-plan-r1.json`, `completed-*-delete-receipt-r1.json`, `.deleted.jsonl`에 있다. 전체 연결은 `local_data/experiment_retirement_20261123/actual-completed-data-deletion-final-r30.json`이다. R7 임시 복원 사본의 생성/삭제 순증0은 포함하지 않았다. 각 trial `RAW_DATA_RETIRED.json`에 역사적 복원 영수증과 현재 raw 부재를 명시했다. 프로젝트 밖/NAS·소스·지도·고정센서·모델·Git·최종 결과는 삭제하지 않았다.


### 2026-11-24 종료 R8 고정160초 실험의 실제 삭제

분석이 완료된 R8 고정160초 NORMAL 추종/거부 자료 한 건만 실제 삭제했다. source-ready wakeup·출력 갱신·HOLD0 분석과 후속 실제 재사용 검증, 현재 R31/새 Simulator 실패 원본 비의존성, bag/ray 종료·정지·복원, 열린 FD/inode/mmap 부재를 확인했다. R8 무작위 case1 및 현재 R29/R29b/R30와 새 RETURN/간격/시각 실패 원본은 모두 유지했다. 옛 R8 고정 시험의 추월 실패 판정도 유지한다.

삭제 대상은 d100_source_ready_wakeup_20261122_r8/d100_native_fixed_start5_npc25_k5_pass20_r8 안의 bag_0.db3.gz와 ray/CDR 7,454개, 합계7,455파일/13,139,760,600바이트(12.24GiB)다. 압축본까지 실제 삭제했으며 결과JSON·sample·보고서·소스·복원 영수증 등89개와 별도 보호 자료를 전후 SHA로 재확인했다. RAW_DATA_RETIRED.json은 과거 압축 복원 영수증이 역사 기록이며 현재 직접 원본 재생은 불가능함을 명시한다.

정리 직전 여유16,303,063,040바이트(15.1834GiB), 직후29,460,889,600바이트(27.4376GiB), 실제 증가13,157,826,560바이트다. 정확한 바이트 값은 영수증 before_disk/after_disk를 우선한다. 목록·삭제 영수증·파일별 journal은 local_data/experiment_retirement_20261123/completed-r8-fixed-delete-plan-20261124.json, completed-r8-fixed-delete-receipt-20261124.json 및 .deleted.jsonl이다. 코드·지도·모델·고정센서·Git·프로젝트 외부/NAS는 대상이 아니다. 현재 미해결 원본은 검증이 끝날 때까지 보존한다.
