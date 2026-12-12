# S4 실험 데이터 추가 정리 — 2026-11-27 UTC

이번 정리로 `local_data`가 **182.35GiB에서 149.38GiB로 32.97GiB** 줄었다. 같은 SSD 파티션의 가용 공간은 **90.53GiB에서 123.48GiB**로 늘었다. 파일 2,856개(할당량 16.41GiB)를 실제 삭제했다. 바이트가 동일한 다른 기록 4,460쌍의 물리 저장을 합쳐 16.60GiB의 중복 할당을 줄였다. 해당 경로들은 그대로 읽을 수 있다. 새 정리 영수증이 차지한 공간과 SSD에서 동시에 발생한 쓰기 때문에 각 수치의 합이 순변화와 소폭 다르다. [전후 수치와 배치별 영수증](/workspace/local_data/storage_minimization_20261127/minimization-summary.json)

## 분류와 적용 범위

| 분류 | 이번 처리와 근거 |
| --- | --- |
| 현재 자율주행 실행 필수 | K-City MGeo·HDMap, 지도 원본, 경로, 측량 도로 v37, 고정 센서와 A/B/C/D의 설치 Launch·YAML을 유지했다. 현행 native capture 실행 파일과 빌드 영수증도 유지했다. |
| 회귀 테스트 필수 | 코드, 현재 fixture와 참조 가능한 설정을 유지했다. 이전 영수증에 기록된 선정과 동일한 1,775개를 정리 후 재실행했다. |
| 현재 D 미해결 재현 | 최신 Case2 세 시험, Case1 원본, Case3 원래 배치와 GPS·시각 재시험, R31 공식 비교 R29·R29b·R30의 고유 원본 및 해당 프로필을 유지했다. |
| 완료 시나리오 대표 검증 | A 전 구간 NORMAL과 장애물 앞 정지, B Lane/Offset 및 자연 합류, C 실제 NPC ID·운동, D29·D61·D97과 R7b의 대표 성공 또는 실현된 추월·복귀 구간 증거를 유지했다. |
| 이미 해결된 과거 원본 | 현재 실행·회귀 비의존성과 결과 보존을 확인한 K-City 및 정적 bag, 이전 D bag, 사용이 끝난 D83 진단과 R6 Actor 시각 감사 원본을 선정해 삭제했다. 실패 판정과 보고서는 보존했다. |
| 중복 데이터 | 종료 시험의 `samples-stream.jsonl` 전체가 봉인본의 줄 경계에 맞는 바이트 접두부인 44개를 삭제했다. 모든 바이트와 보존본의 SHA256을 검사했다. 같은 `samples.jsonl`/봉인본 및 CDR은 경로·내용·소유권·모드를 유지하면서 같은 inode로 합쳤다. 교체한 경로의 이전 mtime은 영수증에 기록했다. |
| 재생성 가능한 산출물 | 복원 가능한 폐기 대상 D83 진단 보관본을 삭제했다. 현재 native 기록 실행 파일, 빌드 지문, 제출된 감사 결과와 설정은 유지했다. |
| 불필요한 임시 데이터 | 사용이 끝난 D83 임시 tar와 ray/CDR 사본을 확인했다. 실제 후속 D84에서는 32/32 제동 RPC 반영이 기록되어 있으며, 해당 판단과 보존 보고서는 삭제 계획에 연결했다. |

삭제 직전 종료·봉인 상태, 현재 코드·회귀 비의존성, 관련 결과 및 보고서 SHA, 프로젝트 내부의 정확한 경로와 파일 크기를 검사했다. DevContainer와 호스트에서 읽을 수 있는 프로세스의 열린 파일·inode·매핑과 recorder도 확인했다. 호스트의 보호된 시스템 프로세스 FD는 권한상 직접 읽을 수 없는 경우가 있어 그 수를 각 영수증에 남겼다. 정리 대상의 프로젝트 실행과 recorder는 확인된 범위에서 없었다. 실제 삭제 후 각 경로의 부재와 결과 해시를 대조했다. [파일별 삭제 목록](/workspace/local_data/storage_minimization_20261127/deleted-files.tsv) [폴더별 삭제량과 중복 절감량](/workspace/local_data/storage_minimization_20261127/cleanup-by-folder.tsv) [샘플 물리 중복 영수증](/workspace/local_data/storage_minimization_20261127/equal-sample-aliases-receipt.json) [CDR 물리 중복 영수증](/workspace/local_data/storage_minimization_20261127/equal-cdr-aliases-receipt.json)

## 남은 대용량 자료

전체 최상위 경로와 하위 **0.5GiB 이상 경로**를 모두 기록했다. 상위·하위 디렉터리의 용량은 서로 포함된다. 전체 용량 계산에는 하드링크의 같은 inode를 한 번만 포함했다. [남은 폴더별 용량·분류·보존 근거](/workspace/local_data/storage_minimization_20261127/retained-inventory.tsv) [정리 전 형식별 분포](/workspace/local_data/storage_minimization_20261127/source-inventory.json)

| 최상위 폴더 | GiB | 큰 비중을 차지하는 내용 |
| --- | ---: | --- |
| `s4_d_fixed_sensor_20261120` | 124.87 | 최신 D 및 R31, 실제 Case1/2/3 기록, 대표 복귀 증거, 종결 및 의존성이 불명확한 나머지 원본 |
| `s4_final_completion_20261118` | 6.99 | 실행 입력인 측량 도로 v37과 v23–v61의 회귀 및 감사 결과 |
| `s4_static_integrated_validation_20261118` | 5.11 | 정적 회피·도로 포함·자연 합류의 완료 시나리오 대표 기록과 상세 시계열 |
| `s4_d_dynamic_overtake_20261119` | 3.08 | D29 실제 추월 대표 bag과 당시 경로·추적·안전 감사 |
| `s4_b_static20_20261119` | 2.97 | B 독립 검증의 Lane/Offset·합류 상세 기록과 진입 재현 입력 |
| `s4_followup_20261118` | 1.72 | `random10`·`regression10` 실제 비교와 전체 경로 시계열 |
| `s4_a_scurve_20261119` | 0.90 | A 전 구간 주행, 장애물 정지 및 A378 재현 |
| `lane_candidate_comparison_20261117_230904` | 0.57 | 초기 lane 후보의 속도·yaw 비교 |
| `s4_live_validation_20261117` | 0.54 | 초기 정적 10/15km/h 옥타곤·경로 진행 검증 |
| `s4_integrated_lattice_20261117` | 0.52 | 최소 Offset, pair queue, 발행 주기 판정 자료 |

최신 Case2 3회, R31 공식 비교 3회, 원래 Case1 1회의 시험 디렉터리만 총 **23.06GiB**다. 여기에는 R7b의 실제 복귀와 Actor 시각 감사, 두 Case3 기록, D29·D97 대표 증거, A/B/C 및 v61 결과가 포함되지 않는다. R10, R11b 및 R12b는 각각 발행 지연, 추적 stale, 중복 ID의 고유 입력을 담고 있으며 실제 후속 결과만으로 원본을 폐기해도 되는지가 확인되지 않았다. R16 Case3 재시험에는 늦은 GPS epoch와 Localization/Coordinator 비교가 있어 최초 Case3 기록과 별도로 유지했다. 20–30GiB는 이번 범위에서 달성하지 못했다. 꾸러미 안의 고유 원본은 원인과 후속 수정 검증이 연결된 경우에만 다음 정리에서 폐기할 수 있다. [D100 분석 기록](/workspace/docs/s4_d_timing_trace_d100.md) [R31 검토 및 보호 원본 영수증](/workspace/local_data/storage_minimization_20261127/post-minimization-dependencies-and-resume.json)

## 앞으로의 기록 정책

| 시험 유형 | 기록 범위 | 보존과 정리 |
| --- | --- | --- |
| 일반 개발 시험 | 재현하려는 가설과 구간을 사전에 명시한다. 단일 원인 분석에 필요한 기존 시각·센서 신선도·추적·Planning·Control 자료와 재현 입력만 선택한다. 기존 안전 정지와 감시 수집은 계속 적용한다. | 케이스별로 최신 미해결 원본과 원인이 달라 새로 필요한 자료만 계속 보유한다. 분석·수정·후속 검증이 연결되면 이전 원본·복원 DB·압축본을 삭제한다. 결과 JSON, 정량 요약, 재현 명령, 소스·프로필 지문과 종료 영수증은 남긴다. |
| 정식 안전 검증 | 기존 bag 토픽, 두 LiDAR 원본 CDR과 독립 점검용 ray, Ego·GPS·IMU·Localization·Tracking·Planning·Control, 실제 조향·제동과 충돌·경계 감사를 유지한다. 유형을 정식으로 표시하고 시험 전에 기록 예산·종료용 여유를 계산한다. | 최신 미해결/지정 원본과 서로 다른 배치의 대표 성공 원본, 병행 안전 감사와 최종 결과를 보존한다. 이전 원본 폐기는 대체 재현과 감사 완료를 파일 단위로 확인한 뒤 영수증에 남긴다. |

`rosbag`과 독립 ray archive에 동일한 원본 PointCloud2가 전달될 수 있고, 종료 전 `samples-stream.jsonl`과 종료 후 봉인본에도 공통 기록이 있다. 일반 시험에서 같은 원본을 추가 JSONL에 직렬화하는 선택을 피하고, 정식 검증에서는 기존 `--record-bag --evidence-format native_compact --ray-authoritative-raw --ray-evidence-format match_bag`의 적격성을 이용할 수 있다. bag의 원본 참조와 archive의 실제 CDR 수신, 전체 SHA 및 source 커버리지가 맞고 봉인·독립 검사가 완료되어야 한다. 좌표 변환을 검증하는 ray는 CDR과 기록 목적이 달라 유지한다. 이미 최신 D는 원자적 봉인 후 `samples.jsonl`과 봉인본에 하드링크를 사용한다. 중단 복구용 스트림은 봉인본이 전체 필요 내용을 복구할 수 있을 때만 정리한다. 옵션이나 운영 기본값은 이번 작업에서 수정하지 않았다. [기존 시험 실행기](/workspace/tools/s4_d_morai_overtake_trial.py) [권위 CDR 검증](/workspace/tools/s4_d_authoritative_raw.py) [샘플 봉인](/workspace/tools/s4_d_samples.py)

공간 예산은 같은 형식의 닫힌 시험에서 계측한 최대 기록률을 사용하고, 정식 시험은 기존 시험 시간과 종료·봉인 여유를 유지한다. 최근 Case2 source-join의 기록 예산은 최대 36,117,279바이트/초, 주행 상한 110초와 종료 25초, 1.5배 기록 여유 및 8GiB 종료 예비를 적용해 **15,903,683,614바이트(14.81GiB)**였다. 일반 개발의 신규 가변 기록에는 프로젝트 합산 30GiB를 운영상 권고 한도로 둔다. 보호 원본·지도·정식 대표 보존본은 별도로 집계하고, 총량과 SSD 잔량을 함께 점검한다. 새 시험의 예상 기록량이 운영 한도를 넘기면 적격한 종료 기록을 먼저 정리하거나 신규 기록을 보류한다. 용량 확보를 위해 주행 중 정식 안전 증거를 줄이지 않는다. [기존 기록 예산 계산](/workspace/tools/s4_d_recording_budget.py)

## 정리 후 검증

- A/B/C/D의 독립 Launch를 `--show-args`로 읽고 실제 설치 파일 SHA와 소스 SHA를 비교했다. 프로필이 가리키는 실행 입력을 확인했다. 지도·실제 도로 로더에서 MGeo 링크 352개, HDMap 정합 링크 179개, 측량 도로 셀 35,858개와 입력 SHA 16개를 확인했다.
- 원래 18개 경유지의 저장 경로를 읽었다. Case2 시드 `2026112206`의 동일 경로 `A219BS010310 → A219BS010314` 및 목적지 `A119BS010263`를 다시 계산했다. 원래의 534점 SHA256, 링크·노드 순서, 경로 길이 265.987m가 일치했다.
- 최신 Case2 3회의 bag 조각 36/27/9개와 ray/CDR 등록 4,667/3,546/1,259건을 확인했다. bag 조각의 존재와 ray/CDR 파일의 SHA256을 manifest에 대조했다. R31 공식 세 corpus와 Case1 원본도 같은 방식으로 확인했다. D29 대표 bag 및 D61 안전 감사 SHA가 이전 영수증과 일치했다.
- 같은 선정 회귀 **1,775개 통과, 실패·오류·건너뜀 0**. 브랜치 `s4-finish@ca5e067`, 기존 추적 변경 상태, 설치 Planning 및 D 지문, 센서 인증서, 최신 프로필 SHA와 `RESUME_STATE.json`의 SHA 및 29개 고유 참조를 확인했다.
- 최신 D는 보존한 상태와 데이터로 재개할 수 있다. 사용자 지시에 따라 실주행은 보류했고 이번에 MORAI 실험을 수행하지 않았다. 추후 실제 출발은 기존 최신 원시 센서·제동 ACK·정지 90초 판정에 따른다.

[오프라인 의존성·Case2 경로·보호 시험 원본 검증](/workspace/local_data/storage_minimization_20261127/post-minimization-dependencies-and-resume.json) [동일 선정 회귀 영수증](/workspace/local_data/storage_minimization_20261127/post-minimization-selected-regressions.json)
