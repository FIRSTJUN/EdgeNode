# MORAI Zebra 횡단보도 검출 수정 — 2026-11-17

## 확인한 원인과 확인하지 못한 부분

실행 중 카메라나 ROS 노드에 접근하지 않고 소스와 기존 저장 영상만 조사했다.
따라서 현재 화면의 프레임별 실패 원인은 확정하지 않는다.
그러나 제공된 실행 파라미터(ROI=.2/.3/.8/.72, V>=170, S<=100)로
저장 MORAI 횡단보도 영상의 score=0 미검출을 재현했다.

기존 코드는 minAreaRect의 네 변 중 가장 긴 변의 atan2 각도를 [-90,90)로 정규화했다.
이 각도는 항상 도로 진행 방향을 뜻하지 않는다. 세로 장축은 ±90도 부근이며
원근으로 납작해진 띠는 영상에서 가로 장축이 될 수도 있다.
가로 띠/기존 zebra_pieces를 분리하기 **전에** 공통으로 다음 조건을 적용했다.

- 단축 2px 미만 또는 `stripe_max_thickness_ratio * height` 초과이면 탈락.
  480px 영상에서는 21.6px로, 세로 Zebra의 폭도 이 한계를 적용받았다.
- 장축 각도가 수평에서 15도 초과이면 탈락. 세로/기울어진 Zebra가 여기서 제거된다.
- contour 면적 / minAreaRect 면적 <0.65이면 탈락.
- 살아남더라도 기존 zebra_pieces는 장축 길이 25.6~128px(640px 기준),
  종횡비 >=2.5, 유사 y/각도/폭/간격을 요구했다. 납작한 근사 사각형도 종횡비에서 탈락했다.

실제 저장 영상 `dataset/traffic_light/selected/images/20261103_210154_878_000260.jpg`에서:

- HSV 흰 픽셀 43,955개, opening 이후 41,589개, contour 35개.
  즉 마스크나 morphology가 모든 횡단보도를 없앤 상황이 아니다.
- 중앙 부근의 투영 마킹은 장축 약29px/단축18px처럼 종횡비가 2.5 미만이었다.
- 다른 저장 장면은 V170/S100에서 노면/보닛이 흰 마스크와 연결되어
  약383×65px의 거대 contour가 됐고 크기 조건에서 제거됐다.
- 세로/넓은 Zebra 탈락과 낮은 HSV 문턱의 합쳐진 영역은 별개의 문제다.
  각도만 90도로 늘리거나 HSV 문턱만 낮추면 해결되지 않는다.
- 기존 score는 조건을 통과한 그룹이 있을 때만 계산됐다. 모든 그룹이 탈락하면
  초기값 0/stripes=[]를 그대로 반환해 실패 단계가 드러나지 않았다.

## 변경한 방식

가로 평행 띠의 기존 크기/각도/패턴 검사는 유지했다.
별도의 FORWARD_ZEBRA 모드는 세로 또는 원근으로 납작해진 복수 사각형을 검증한다.

1. 기존 HSV/opening contour와 수평 white top-hat으로 분리한 국소 밝은 마킹을 검사한다.
   넓고 균일한 밝은 노면/보닛은 국소 대비 조건을 통과하지 못한다.
2. 기존 가로 두께/15도 규칙과 별개의 단축 크기·투영 높이·형태 검사를 적용한다.
   세로 장축은 수직 기준 최대35도 기울기까지 허용한다.
   원근으로 눌린 근사 사각형은 별도의 높이/폭 조건으로 허용한다.
3. 채움, convex hull solidity>=0.90, 25/50/75% 높이의 폭 프로필로
   화살표·마름모·글자처럼 뾰족하거나 오목한 형태를 배제한다.
4. 최소3개, 유사 크기, 일정한 x 간격, 충분한 중앙 가로 폭,
   상단/하단 행의 기울기와 잔차를 검사한다.
   ROI에 잘린 조각과 새 모드의 영상 상단 영역(y<0.45H)은 거부한다.
5. 두 마스크에서 같은 조각을 중복 집계하지 않는다. 그룹 탐색 후보는 최대64개다.
6. 대비 마스크에서 분리된 기존 압축 가로 Zebra도 기존 행 패턴으로 검사한다.
   이 경로는 COMPRESSED_ZEBRA_LOCAL_CONTRAST로 구분한다.
   압축 행에는 중심 간격뿐 아니라 실제 어두운 조각 간격도 요구한다.
   대비 경로에는 두께 유사성도 검사한다.

오프라인 152장 탐색에서 새 대비 경로가 밝은 배경의 인접 조각을 횡단보도로 묶는 사례를
발견했다(`20261103_210152_211_000255.jpg`). 조각 사이 어두운 간격 조건을 추가하고
해당 장면을 음성 회귀에 포함했다. 모든 실제 환경의 오검출 방지를 보장하는 검증은 아니다.

거리 계산식/nominal 카메라 값/시간 안정화는 변경하지 않았다.
새 거리 알고리즘이나 Planning 정지 정책을 구현하지 않았다.
YAML/Config의 기존 ROI=.20/.45/.80/.72, V220/S75, 가로 각도15도도 그대로다.
사용자 파라미터는 오프라인 Config 객체에만 넣었고 실행 중 ROS 파라미터를 바꾸지 않았다.

## 진단과 ROS 호환성

기존 detected/stable/score/stripes/distance/source stamp와 ROS 토픽 형식은 유지한다.
status JSON에 pattern_type, diagnostics, candidates를 추가했다.

- white_pixels, morphology_pixels, contour_count: 기존 HSV/opening 경로의 처리량.
- rejected_size/angle/shape, rejected_width_aspect_or_center: 가로 경로 탈락 수.
  최초 탈락 조건으로 분류하므로 한 contour를 모든 사유에 중복 집계하지 않는다.
- zebra_contour_count/contrast_pixels/forward_candidates/contrast_row_candidates,
  zebra_rejected, zebra_group_rejected, zebra_piece_geometry: 새 경로의 단계별 진단.
  두 마스크의 raw contour 수는 중복을 포함하며 최종 후보는 중복 제거한다.
- NO_WHITE_PIXELS / MORPHOLOGY_REMOVED_ALL / NO_ELIGIBLE_PIECES /
  NO_CONSISTENT_PATTERN / PATTERN_SCORE_TOO_LOW: 검출 실패 이유.
- candidates에는 모드, 마스크 출처, polygon, 후보/탈락 이유를 넣으며 최대160개다.
  진단 polygon 제한은 검출용 최종 group을 제한하지 않는다.

debug는 보라색=탈락, 주황색=패턴 검사 전 조각 후보, 초록색=선택 그룹으로 표시한다.
큰 contour에는 H:/Z:와 사유를 표시한다. 이미지·진단 수치·최종 이유도 함께 표시한다.
stale/disabled/decode 실패 상태에서는 과거 score/stripes/candidates를 지워
지난 영상의 결과가 현재 결과처럼 남지 않게 했다. 이때 diagnostics.processed=false다.

## 변경 파일

- edgenode_perception/crosswalk_logic.py
- edgenode_perception/crosswalk_detector.py
- config/crosswalk.yaml: 새 Zebra 모드의 설정값만 추가.
- test/test_crosswalk_zebra.py
- test/test_crosswalk_detector_offline.py
- 이 문서.

YOLO 모델/5클래스·좌회전 판단·Planning·글로벌 패스·정지 정책 소스는 수정하지 않았다.

## 실제 영상 검증과 한계

`local_data/crosswalk_detection_audit_20261117/results.json`에 이미지 경로,
수동 검수 기대값, 이전/이후 결과와 최종 진단을 저장했다.
같은 디렉터리에 HSV/opening 마스크와 후보·탈락 이유 debug JPEG도 보관했다.

| 설정 | 수동 검수 15장 | 수정 전 일치 | 수정 후 일치 |
|---|---:|---:|---:|
| 제공된 실행 ROI/V170/S100 | 횡단보도9 + 비횡단보도6 | 6/15 | 15/15 |
| 소스 기본 ROI/V220/S75 | 같은 영상 | 14/15 | 14/15 |

양성9장 중8장은 같은 정지 장면의 연속 영상이다. 독립된9개 환경이 아니다.
실제 음성 영상에는 일반 도로·차선·화살표·정지선/밝은 배경 장면이 있다.
버스전용 표시를 독립적으로 검수한 실제 음성 세트는 확보하지 못했고 합성으로만 검사했다.
기본 V220 설정은 그늘진 실영상 1장을 여전히 놓친다. 실제 실행 설정이나 저장 카메라
보정값을 바꿔 해결했다고 보고하지 않는다. 현재 MORAI 화면 자체는 수집/검증하지 않았다.
미라벨 전체152장 스캔의 최종 검출은2장이지만 전체 정답 라벨이 없어 정확도/재현율로 계산하지 않는다.

합성 회귀에는 세로/±25도 사각형, 두꺼운 조각, 원근 사다리꼴, 납작한 조각의 양성,
일반 차선/단일 정지선/화살표/버스 문자·청색선/균일 노면/마름모/잘못된 행·간격/
ROI 잘림의 음성을 포함했다. 실제 tick은 모의 clock/publisher로만 호출했다.

최종 회귀: **534 passed / 80 skipped (9.48초)**.
범위는 Perception 전체와 기존 Planning의 횡단보도 보정·정지선 접근 관련 테스트다.
ROS init/Context.init/Node 생성을 pytest.skip으로 차단했으며,
80개 생략된 테스트의 실제 ROS 통신을 수행했다고 주장하지 않는다.
ROS topic 호환성은 실제 detector.tick을 모의 clock/publisher로 호출해 별도로 확인했다.

## 추후 적용 절차 — 이번에는 실행하지 않음

현재 프로세스/화면/파라미터/enable_drive는 건드리지 않았다. 빌드나 설치도 하지 않았다.
적용은 사용자가 별도의 정비 시간을 정한 뒤 진행해야 한다.
기존 overlay와 분리해 빌드하려면 컨테이너의 `/workspace/ros2_ws`에서 다음을 사용한다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws
colcon --log-base /tmp/crosswalk-fix-log build --packages-select edgenode_perception \
  --build-base /tmp/crosswalk-fix-build --install-base /tmp/crosswalk-fix-install
```

정비 시간에 기존 detector 하나만 정상 종료한 다음 새 shell에서 새 overlay를 source하고
기존 운영 절차로 detector 하나만 기동한다. MORAI·카메라·Planning 재시작은 필요하지 않다.
현재 제공된 인식 파라미터를 유지하려면 다음처럼 YAML 뒤에 명시적으로 전달한다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash
source /tmp/crosswalk-fix-install/setup.bash
ros2 run edgenode_perception crosswalk_detector --ros-args \
  --params-file /workspace/ros2_ws/src/edgenode_perception/config/crosswalk.yaml \
  -p crosswalk_roi:='[0.2, 0.3, 0.8, 0.72]' \
  -p white_min_value:=170 -p white_max_saturation:=100
```

실행 중 detector가 있을 때 위 명령을 추가 실행하면 안 된다.
새 소스가 실행 중 프로세스에 자동 반영됐다고 간주하지 않는다.
출력 topic의 diagnostics/pattern_type과 debug에서 후보·탈락 사유를 확인한다.
이 절차는 후속 적용 안내이며 이번 작업에서 수행한 명령이 아니다.
