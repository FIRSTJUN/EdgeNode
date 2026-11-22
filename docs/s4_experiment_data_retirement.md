# 사용 완료 실험 원본 정리 — 2026-11-22

사용자는 성공·실패 모두 분석이 끝난 rosbag·압축본·ray/CDR·임시 복원본을 실제 삭제하도록 정책을 변경했다. 코드·ROS 패키지·Python/C++·YAML/Launch·센서 고정값·지도/Global Path·모델/실행 리소스·완료 커밋·최종 JSON/안전 감사/성능·테스트/빌드·실제 실행 명령은 유지한다. 미해결 D85 분석과 수정 검증에 필요한 원본은 현재 정리 대상에서 제외했다.

첫 정리는 완료 v61/A/B/C 네 실험 루트의 bag만 대상으로 했다. 완료 커밋, 종료 metadata, 성공 또는 terminal error, rosbag exit0, 최종 보고서/색인 SHA, 소스 파일 미사용을 확인했다. 파일별 절대 경로·크기·inode·mtime을 기록한 명시 목록 외에는 삭제하지 않았다. 다른 사용자 데이터·NAS·프로젝트 외부 파일·D 원본을 삭제하지 않았다. 삭제 보호4검사가 통과했다.

영구 기록은 `/workspace/local_data/experiment_retirement_20261122/`의 `completed-baselines-plan-r2.json`, `completed-baselines-deletion-receipt-r2.json`, 같은 접두사의 `.deleted.jsonl`, `retirement-guards-r1.xml`이다. 종료 bag304개 데이터 파일156,807,188,480바이트를 실제 삭제했다. 관측된 여유 증가량은156,806,230,016바이트이며 정리 직후 실제 여유164,370,923,520바이트(약153.1GiB)다. 삭제 전 여유는7,564,693,504바이트였다. `df -h`/`du -sh` 전후 결과를 같은 폴더에 연결한다.

각 bag의 `RAW_DATA_RETIRED.json`과 최종 패키지의 `raw-data-availability-20261122.json`은 원본 부재를 명시한다. 기존 evidence-index의 bag SHA와 경로는 당시 결과의 역사적 기록이다. 현재 그 bag을 직접 재생하거나 센서 원본으로 다시 검증할 수 있다고 해석하지 않는다. 기존 완료 알고리즘의 실제 재현은 보존된 코드·설정·지도와 MORAI의 새 센서 입력으로 수행한다. 보고서 원래 수치·완료 커밋은 그대로이며 원본 부재 주석만 추가했다.

D 완료 후 분석이 끝난 A~D의 나머지 대용량 원본도 같은 조건으로 정리한다. E와F 역시 분석·수정 재검증 종료 뒤 목록을 기록하고 원본을 삭제한다. 현재 기록기/분석기에서 쓰는 파일과 판정 미확정 시험의 유일 원본은 삭제하지 않는다. Git push는 사용자가 수행한다.

## 이전 정적 실험 추가 정리

MORAI 로그인 대기 중 이전 정적 S4 다섯 프로젝트 루트를 추가 점검했다. v61 완료 커밋의 현재 이력 포함, 최종 보고서·결과 색인, 각 시험 종료 metadata와 성공/실패 요약, 실행 코드의 원시 bag 비의존, 현재 열린 파일 부재를 확인했다. `s4_followup_20261118`, `s4_integrated_lattice_20261117`, `s4_live_validation_20261117`, `s4_resume_20261117_2128`, `s4_static_integrated_validation_20261118` 안의 명시175개 bag 데이터 파일만 삭제했다. 압축본을 남기는 방식이 아니며 목록의 `.db3.zst` 등 실제 원본 표현을 제거했다. 코드·지도·센서·모델·경로·결과 JSON/JSONL·로그·그림·소스 묶음은 유지했다. 미해결 D 원본은 제외했다.

추가 삭제량은37,657,185,872바이트, 실제 여유 증가37,657,149,440바이트다. 직후 남은 공간은150,181,519,360바이트(약139.9GiB, `df`140G)다. 앞선 완료 버전 정리를 합한 삭제 데이터 파일은479개, 논리 삭제량194,464,374,352바이트다. 새 삭제 보호9검사가 통과했다. 두 이전 자료는 종료·판정 또는 명시 bag 구조 근거가 부족해 보호했다: `s4_live_validation_20261117/baseline_bag`, `s4_static_integrated_validation_20261118/final_v12_static10/multi_lane10/bag`. 이를 삭제 완료로 집계하지 않는다.

영수증은 같은 정리 루트의 `legacy-static-closed-bags-plan-r2.json`, `legacy-static-closed-bags-deletion-receipt-r2.json`, 대응 `.deleted.jsonl`, `legacy-static-retirement-guards-r1.xml`과 `legacy-static-before/after-df/du` 기록이다. 각 삭제 bag에 `RAW_DATA_RETIRED.json`, 각 루트에 `raw-data-availability-20261122.json`을 남겼다. 해당 원본의 직접 재생·원본 재검증은 불가능하며 과거 보고서의 원본 경로·SHA는 역사적 기록으로만 해석한다. 사용자가 실제 MORAI로 실행하는 데 필요한 리소스는 삭제하지 않았다.
