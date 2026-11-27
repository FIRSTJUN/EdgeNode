# EdgeNode 저장공간 조사와 50GiB 확보안

2026-11-26 UTC에 Ubuntu 호스트와 EdgeNode DevContainer를 각각 조회했다. 호스트 프로젝트 경로는 `/home/a/프프/EdgeNode`, 컨테이너 경로는 `/workspace`다. 프로젝트와 Docker의 저장공간은 Ubuntu의 `/dev/nvme0n1p4` ext4를 공유한다. 조사 종료 시 여유 **10.97GiB**, 50GiB까지 **39.03GiB**가 필요하다. 호스트에 별도로 마운트된 영구 데이터 볼륨은 확인되지 않았다. 마운트되지 않은 `/dev/nvme0n1p2`는 같은 물리 SSD의 NTFS 파티션이며 사용 가능 공간과 데이터 소유권이 미확인이다. `/dev/shm`은 휘발성 메모리다. 같은 파티션 내 이동의 회수량은 0이다.

[호스트 실측과 전체 Docker 목록](../local_data/storage_audit_20261126/ubuntu-host-storage.json) · [호스트 추가 경로 및 열린 파일 검사](../local_data/storage_audit_20261126/ubuntu-host-selected-paths.json) · [바이트와 승인 범위 요약](../local_data/storage_audit_20261126/storage-decision-summary.json)

## 1. 실제 실행 필수

- K-City MGeo/HDMap, 측량 도로 `s4_final_completion_20261118/surveyed-roads-v37.json`, 저장 기본 경로, 지도 원본, 모델, 고정 센서와 DDS 설정을 보존한다. 현재 D 프로필의 지도·측량 로딩과 저장 경로·case2 재생을 검증했다. [local_data 실행 의존성](../local_data/storage_audit_20261126/local-data-dependencies.md)
- 최신 D 작업의 프로필, 시나리오 계획, Launch·검사 runner와 핀, 고정 센서 증명, D78 소켓 감사 라이브러리, `RESUME_STATE.json`은 유지한다. `ros2_ws/install`의 링크 중 726개가 현재 `ros2_ws/build`를 가리킨다. 현재 빌드 전체를 치우면 정상 D Launch와 메시지 패키지 사용이 깨질 수 있다.
- `edgenode-autonomous-1`, `edgenode-autonomous:latest`, Dockerfile 베이스 `ros:humble-ros-base-jammy`, 호스트 `/home/a/Desktop/MoraiLauncher_Lin` 13.42GiB를 보존한다. 다른 프로젝트의 `physicar-sim:local` 약 25.61GB와 `selfcar_noetic20:base` 약 4.68GB도 종료된 컨테이너가 참조한다. 그 컨테이너들과 연결된 볼륨의 예상 회수량은 이번 계획에서 0이다.
- 컨테이너의 현재 D gRPC 보조 환경 `/tmp/edgenode_morai_grpc` 및 연결된 proto 리소스, 설치된 VS Code 확장·서버도 보존한다. 활성 컨테이너 writable layer 78.7GB에는 아래 임시 원본·대화 기록 등이 포함돼 중복 합산하지 않는다.

## 2. 회귀 테스트 필수

- K-City 지도와 저장 경로, 소스 트리 내부 회귀 fixture, 독립 감사 도구, R20 재현 테스트가 읽는 과거 실행 스크립트와 종료 기록을 보존한다. R20 전용 테스트는 3개 통과했으며, 출력 디렉터리 부재를 가정한 1개는 과거 결과가 이미 있어 실패했다. 해당 디렉터리는 보존한다.
- `local_data/kcity_bags/kcity_lane_dataset_01`은 중첩 저장소 `/workspace/rosbags`를 가리킨다. 그 안의 Git LFS 데이터 약 1.99GiB와 Git 메타데이터는 정리 대상에서 제외했다.
- v61·A/B/C 완료 소스와 검증 결과, 최신 D 미해결 시험의 bag·ray/CDR·독립 감사·빌드 영수증은 보존한다. 과거 D29 대표 추월·복귀 원본 및 다른 시험에서 재사용하는 `offline-surveyed-network-cache-d15.pkl`도 보존한다.

## 3. 과거 실험 재현·감사용

| 정확한 대상 묶음 | 파일 수 | 할당량 | 의존성과 삭제 시 손실 |
|---|---:|---:|---|
| `/workspace/local_data/lane_candidate_comparison_20261117_230904` 안의 목록 지정 `bag/bag_0.db3` | 14 | 6.73748GiB | 현재 실행·선정 회귀에서 원본 파일을 읽는 참조는 발견되지 않았다. 종료·차량 정지·장면 복원과 결과 JSON을 확인했다. 삭제하면 2026-11-17 Lane/Offset 비교의 원본 ROS 메시지 재생과 재감사를 잃는다. |
| `/workspace/local_data/s4_d_dynamic_overtake_20261119`의 D29 제외 지정 `*.db3.gz`, `*.db3.zst` | 32 | 32.72794GiB | 이전 센서 배치의 종료 시험이다. 각 종료·정지·복원 요약, bag 메타데이터, 전체 복원 검증 영수증을 확인했다. 삭제하면 해당 과거 시험의 원시 메시지와 독립 재감사 능력을 잃는다. 분석 결과·보고서·원래 판정은 별도로 남는다. |
| 같은 초기 D 루트의 D27·D28 지정 `ray-source-archive.tar.gz` | 3 | 1.04665GiB | 원시 LiDAR CDR와 판단용 ray의 독립 보존 자료다. 삭제하면 해당 실험의 원래 source 시각으로 원본을 다시 대조할 수 없다. 50GiB 산정의 기본안에서 제외했다. |

정확한 절대 경로, 파일별 할당 바이트·inode·mtime, 관련 요약·메타데이터·영수증의 SHA256, 제거 시 손실을 [후보 TSV](../local_data/storage_audit_20261126/project-closed-archive-candidates.tsv)와 [후보 JSON](../local_data/storage_audit_20261126/project-closed-archive-candidates.json)에 보존했다. 후보에서 호스트와 컨테이너가 읽을 수 있는 열린 FD는 관찰되지 않았다. 호스트에서 156개 PID의 FD를 열람했고 권한 제한 617개가 있었다. 승인된 작업 직전에는 열린 파일과 식별자를 다시 확인해야 한다.

- D 네이티브 임시 링 `/tmp/edgenode_d_raw_clouds`, `/tmp/edgenode_d_main_clouds`, `/tmp/edgenode_d_ray_frames`의 내용은 각각 **18.31 / 1.96 / 3.63GiB**, 총 **23.91GiB**다. 닫힌 시험의 ray 아카이브 매니페스트 125개에서 동일 논리 경로·크기로 연결되는 사본은 0개였다. 종료 후 기록된 고유 샘플일 가능성이 있어 현재 최신 D 및 미해결 원본 보호 범위로 취급하고 회수량은 0으로 산정했다. [정확한 세션·파일 경로](../local_data/storage_audit_20261126/transport-scratch-inventory.jsonl)
- 컨테이너 `/home/dev/.codex/sessions` 약 **42.38GiB**는 개발 세션 기록이다. 현재 대화 복구와 과거 작업 추적에 필요한 자료로 보호한다. 프로젝트 `logs`, `debug_frames`, A/B/C와 v61 완료 자료, 과거 빌드 로그, 사용자 Desktop·Downloads의 백업도 보존한다. 프로젝트의 32KiB~128MiB 백업·압축 파일을 크기·SHA256으로 비교한 범위에서 바이트가 같은 추가 백업 쌍은 확인되지 않았다. [백업 검사 범위](../local_data/storage_audit_20261126/byte-identical-backup-observations.json)

## 4. 실행·검증에 영향 없는 재생성 가능 자료

| 대상 | 예상 회수량 | 삭제 시 영향 및 주의점 |
|---|---:|---|
| `/tmp/d17-bag3.yBjs4o/restored/bag_0.db3` ~ `bag_6.db3` | 0.408GiB | 임시 비압축 R17 복원본. 별도 보존된 7개 zstd 청크를 메모리에서 전체 복원해 SHA256과 크기를 확인했다. 임시 사본만 사라진다. [7개 원본 대조](../local_data/storage_audit_20261126/duplicate-restored-db3.json) |
| `/home/dev/.vscode-server/extensionsCache/openai.chatgpt-26.1120.41243-linux-x64`, `openai.chatgpt-26.1120.50957-linux-x64` | 약 0.683GiB | 설치된 확장과 별개인 내려받기 사본이다. 이전 버전 오프라인 재설치 편의가 줄어든다. D 재개에 필요한 활성 확장과 Codex 세션은 유지한다. |
| `/workspace/.pytest_cache`, `/workspace/ros2_ws/.pytest_cache`, `/workspace/ros2_ws/src/.pytest_cache`, `/workspace/tools/.pytest_cache` | 1MiB 미만 | 이전 테스트 선택·실패 캐시만 초기화된다. 실행 코드와 XML·결과 JSON은 보존한다. |
| 호스트 `/var/cache/apt/archives`의 다운로드 아카이브, `/home/a/.npm/_cacache` | 약 0.21 / 0.59GiB | 다운로드 캐시 재생성이 필요할 수 있다. Ubuntu apt 디렉터리 일부는 권한 제한이 있어 표시량을 상한 후보로 취급했다. Ubuntu 사용자 캐시 작업은 별도 승인 대상이다. |
| 태그가 없고 컨테이너 참조가 없는 로컬 이미지 6개 — `164d25bdc209`, `0edf096b7e2e`, `d5f0d7d4eed8`, `2e3d970b74b5`, `a9d3097455f6`, `52ad967da604` | 고유 레이어 합계 약 1.19GiB, 공유 레이어 제외 | 옛 로컬 이미지의 재실행 편의가 사라진다. Docker 전체 이미지 추정 회수량은 2.84GiB이며 보존할 태그와 공유 레이어를 포함할 수 있어 위 보수적 양만 후보로 제시한다. |
| Docker 비공유 nonzero 캐시 6개 — `4wq6yfl1h2n5`, `jnam44lk5ne5`, `79g6kampqzy2`, `mtwe246wisus`, `qv38dgxcukqm`, `mv0fouymce4j` | 약 22.9MiB | 후속 빌드가 재계산할 수 있다. 고유 이미지 바이트와 중복 합산하지 않는다. 엔진이 공통으로 보고한 최종 참고치는 이미지 3.052GB, 빌드 캐시 24.04MB다. |

Docker의 전체 이미지 ID와 정확한 캐시 ID, 개별 캐시 경로는 [승인 범위 요약 JSON](../local_data/storage_audit_20261126/storage-decision-summary.json)에 있다. 현재 ros2_ws build·install 및 3.54MiB D 네이티브 기록기 빌드 캐시는 재생성 가능하더라도 실제 기록 준비와 실행 지문에 쓰므로 이번 회수 조합에서 뺐다. 다른 프로젝트 컨테이너, 볼륨, 시스템 로그와 사용자 데이터도 회수량에 합산하지 않았다.

## 50GiB에 도달하는 선택지

1. 데이터 보존을 우선하면 **별도 영구 볼륨에서 최소 40GiB 이상** 여유와 쓰기 가능 경로를 확인한 뒤 rosbag 46개를 복사하고 전체 SHA256·크기 및 복원 경로를 검증한다. 사용자 승인 후 Ubuntu 원본 위치를 회수하면 **39.47GiB 순확보, 예상 여유 50.44GiB**다. 새 볼륨이 Ubuntu와 동일 파티션이면 증가량은 0이다.
2. 별도 볼륨 없이 50GiB가 필요하면 **46개 과거 rosbag의 원본 재감사 능력 상실을 명시적으로 승인**받은 뒤, 파일별 사전 재검증과 결과 보존 확인 후 그 목록만 처리한다. 선택적 과거 ray/CDR 3개까지 포함할 경우 예상 여유는 51.48GiB다. 현시점에서 목표를 달성하기 위해 ray/CDR 3개까지 제거할 필요는 없다. 다른 캐시와 D 임시 링을 합산하지 않은 예상치다.

이번 조사에서는 파일 삭제·이동, Docker prune·초기화, MORAI 프로세스 종료·재시작을 수행하지 않았다. `s4-finish@ca5e067` 및 로컬 코드·고정 센서·지도·경로는 유지했다. [RESUME_STATE.json](../local_data/s4_d_fixed_sensor_20261120/RESUME_STATE.json)의 SHA256은 시작과 종료 시 `2e009f4204505e657371ab762b1463b234a244bf9b4c125664fee7fcb00d886e`로 같다. 이어하기 기록상 D는 미완료이며 마지막 안전 상태는 D 소유 스택 정지, `enable_drive=false`, 실제 P단 및 brake 0.65이다. 최신 정지 검사에서 확인한 GPS 발행 공백은 다음 D 출발 조건에 계속 적용된다.
