# D81 UDP-only 8MiB 비교 — 미완료

기존 기본 전송 프로필은 보존한다. D78/D79/D80의 `dds_receive_8m.xml`은 builtin transport를 유지한 비교였다. 실제11개 D 프로세스의getsockopt/NETLINK16MiB를 확인했으나 수신기별 원본 누락이 남았다. D80 R3에서는 독립 수신기가 받은 실제 전·후방 원본이 D canonical 수신 경로에서 빠진 구간을 확인했다. 공유된 원본 메시지 SHA는 모두 일치하고 UDP 소켓drop 증가는0이었다. 따라서 모든 공백을 센서 발행자 자체 중단이나 커널 수신 큐 초과로 단정하지 않는다.

R3은794완성source·최대0.433초·READY100%·새HOLD0으로 간격 기준에 실패했다. 최악 구간1795268025227000000→1795268025660000000 사이 독립 수신기의 전방3개·후방3개 원본과 canonical후방1개를 비교했다. 전/후방 source1795268025327000000과1795268025445000000은 독립 수신기에 모두 있지만 canonical후방에 없었다. 그때 coordinator의inflight는 비어 있었다. 근거는 `d80-r3-original-versus-paired-layer-analysis.json`과 독립 전체CDR 해시·source/수신 시각 `d80-r3-independent-original-layer.json`이다. 단순히 detector가 느리거나20ms pairing을 기다린 것으로 이 구간 전체를 설명할 수 없다.

D81은 새 명시적 `config/s4_d/dds_udp_only_8m.xml`로 builtin transport를 제외하고 UDPv4 수신 버퍼를8388608바이트로 요청한다. 이는 전송 경로의 분리 비교이며 UDP-only가 원인을 해결했다고 미리 판정하지 않는다. 기존208k·SHM64M·builtin8MiB 설정은 덮어쓰지 않는다. 고정센서·메시지/QoS·sourceclock·0.35초 운영 기준·0.5/0.6초 안전 한도·기하 및 복귀 기준도 유지한다.

코드는 D80 고정 경로 `local_data/s4_d_fixed_sensor_20261120/d80_serialized_runtime_r1/`를 그대로 사용한다. 지문은 `3229fbc21320523287ac15d751d492f672ba5cc02a874af34699b0553c9a024e`이며 D80의790선정검사·2패키지 빌드 근거를 재사용한다. 전송 역할·native소켓 오류 보존4검사도 통과했다. D80스택을 비활성·실제정지 후 종료하고 제어 발행자0개를 확인한 뒤, D81단일 스택을 새기동했다. 실제소켓11개16MiB·브레이크ACK·정지90초855source/최대0.347초/READY100%/새HOLD0/실제정지/Ctrl1을 통과했다. 결과는 `d81-udp8m-r1-*`에 보존한다. 그 뒤 동일실패배치를 실제 재시험했으며 아래 결과와 구분한다.

현재 D는 미완료이며 E/F는 미착수다. 전체 결과 루트는 `/workspace/local_data/s4_d_fixed_sensor_20261120/`다. 이 문서의 비교 설정을 완료된 실제 주행 프로필로 해석하지 않는다.

## 같은 실패 배치의 실제 재시험

`d81_udp8m_fixed_start5_npc25_k5_pass20_r1`은 A301 start5m/NPC25m K5, Ego20/NPC10km/h로 실제 NORMAL→AVOID_ENTRY를 수행하고 최고21.1135298km/h를 기록했다. 약8.16초에 Local Path·목표 속도 등Planning 출력의 신선도가0.6초를 넘어 감시기가 실패로 판정했다. 추월·복귀·NORMAL회복은 하지 못했으므로 성공으로 집계하지 않는다. 실제정지·주행비활성·원래장면 복원과 bag/ray/CDR 완전 무손실 보존을 확인했다.

6종 독립 안전 감사의 사건은 모두0이다. 그러나 동적 순서/통과/복귀 감사는 실패했다. ID감사는 전방46/46개 원본source에서 고유 관측을 연결했지만 후방 관측0이므로 최종 자격을 충족하지 않는다. 이를 이미 통과한 후방ID 검증으로 표현하지 않는다. `d81-udp8m-first-actual-progress-r1.json` 및 trial 안의 각독립감사를 따른다.

완료된 active Planning 시간은 약195–236ms였고 출력이 오래된 마지막구간에도 sensor상태 READY와신선한Ego/추적입력이 관측됐다. active deadline예산은약0.23초, 일부후반 사용source나이는약0.4초였다. callback 지연과deadline deferral의 최종 기여는 추가확인한다. 원본수신 문제가 완전히 사라졌다고 판정하지 않고, 무리하게source예산이나출력신선도 기준을 늘리지 않는다. `d81-first-actual-planning-liveness-analysis-r1.json`에 sample별시각과실행시간을 보존했다.

추가수정을 위해 소유D81스택을 정지했고 제어발행자0개를 확인했다(`d81-owned-stop-before-planning-liveness-r1.json`). 현재D완료·E/F착수를 선언하지 않는다. D80고정아카이브는 그대로 보존하며, 작업트리의마지막빈줄정리는그아카이브의실행바이트를변경하지 않는다.
