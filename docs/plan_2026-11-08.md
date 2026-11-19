# 자동차공학실험 최종 프로젝트 계획서 — RoboRacer 자율주행

Nov 8, 2026 · @이명섭

## 1. 개요

목표는 Dec 17, 2026 최종 시연에서 폐루프 트랙 한 바퀴를 맵이나 SLAM 없이, 센서에 바로 반응하는 방식으로 완주하는 것이다. 카메라 구간은 노란 테이프 차선 추종으로, LiDAR 구간은 wall follow와 gap follow를 병행해 주행한다.

| 구간 | 트랙 비중 | 경계 | 할 일 | 주 센서 |
| --- | --- | --- | --- | --- |
| 구간 1: 카메라 | 약 1/4 | 좌/우 노란 테이프 | 차선 추종 | FLIR BFS-23S3 |
| 구간 2: LiDAR | 약 3/4 | 덕트 파이프 벽 | 파이프 사이 주행 + 장애물(주황 박스) 회피 | YDLIDAR TEA |

- 주행 방향: 트랙 그림의 화살표 기준 반시계 방향 폐루프. 그래서 안쪽 벽이 차량 왼쪽에 온다.
- 모터: 기본 차량 모터는 쓸 수 없고, 수업 시간에 측정한 모터 2종만 쓸 수 있다.
- 분반 수업에서 배운 내용을 반드시 응용해야 한다.
- 배점, 트랙 사양, 시험 규정은 아직 공지되지 않았다. 그래서 수치는 모두 파라미터로 빼둔다.
- Proposal 발표는 Nov 26, 2026, 106호에서 팀당 발표 7분과 질의응답 5분이다. 진행 계획과 역할 분배를 발표한다.

## 2. 하드웨어 구성과 제약

TEA는 Hokuyo보다 시야가 넓고 거리도 길지만, 배열 인덱스 기준이 달라서 랩 코드를 그대로 옮기면 각도가 어긋난다. 카메라는 글로벌 셔터라 주행 중 영상 왜곡은 적지만, 렌즈와 컨러 여부를 먼저 확인해야 한다.

| 항목 | YDLIDAR TEA (사용) | Hokuyo UST-10LX (공식 기본, 참고) | 우리 코드에 주는 영향 |
| --- | --- | --- | --- |
| 시야각 | 300° | 약 270° | 인덱스로 각도를 가정하지 말고 항상 angle\_min + i×angle\_increment로 계산한다. 차체에 맞는 후방 빔은 마스킹한다. |
| 측정 거리 | 0.05–25 m | 약 10 m | 너무 먼 값은 전처리에서 잘라낸다(예: 3 m 상한). |
| 스캔 주파수 / 분해능 | 10 Hz에서 0.12°, 20 Hz에서 0.24°, 30 Hz에서 0.36° | 약 40 Hz / 0.25° | 제어 주기가 Hokuyo보다 느리다. 20 Hz에서 시작하고 속도를 보수적으로 잡는다. |
| 인터페이스 / 전원 | 이더넷, 12 V | 이더넷 | 고정 IP를 설정하고, ydlidar\_ros2\_driver가 TEA를 지원하는지 먼저 확인한다. |

**카메라 — FLIR BFS-23S3** (Sony IMX392 CMOS, 1920×1200, 2.3 MP, 글로벌 셔터, 픽셀 3.45 µm, ADC 10/12-bit, C-mount, 최대 163 FPS, 노출 6 µs–30 s)

- 글로벌 셔터라 빠르게 달려도 차선이 휘어 보이지 않는다. 차선 추종에 유리하다.
- 1920×1200은 차선 검출에 과하다. 640×400 정도로 비닝하거나 ROI를 잡고 30–60 FPS로 쓴다.
- C-mount라 렌즈 초점거리가 화각을 결정한다. 양쪽 테이프가 한 화면에 들어오는지 실측해야 한다.
- 모노 모델이면 색(HSV)으로 노란색을 못 고른다. 그 경우 밝기 대비로 테이프를 찾는다.
- 노출과 화이트밸런스는 자동을 끄고 고정한다. 실내 바닥 반사 때문에 값이 흔들리면 임계값도 흔들린다.

**장착 주의**: 덕트 파이프가 낮아서 LiDAR 스캔 평면이 파이프 위로 지나갈 수 있다. 스캔 높이가 파이프와 장애물 박스에 모두 닿는지 차량에 올리자마자 실측한다.

## 3. 전략 판단: SLAM 대신 reactive 주행

맵을 만들어 경로를 추종하는 방식(SLAM → localization → pure pursuit) 대신, 매 스캔과 매 프레임에 바로 반응하는 방식을 택한다. 이유는 네 가지다.

1. 시간: 실질 개발 기간이 약 5주다. 맵 작성, localization 튜닝, 레이스라인 생성까지 하면 주행 자체를 다듬을 시간이 없다.
2. 카메라 구간에는 벽이 없다: 테이프만 있는 열린 바닥이라 LiDAR로 잡을 특징점이 적고, 이 구간에서 localization이 흰들리기 쉽다.
3. 트랙이 미정이다: 트랙 사양과 장애물 배치가 아직 공지되지 않았다. reactive 방식은 배치가 바뀌어도 파라미터만 다시 맞추면 된다.
4. 팀 역량: ROS를 처음 배우는 팀원이 있다. Lab 3/4는 /scan만 읽고 /drive만 내보내는 단일 노드 구조라 틀을 이해하기 쉽다.

대가는 랩타임이다. 최적 경로를 모르기 때문에 맵 기반보다 느리다. 배점이 완주와 회피 중심이라면 문제가 적고, 속도 배점이 크다면 나중에 속도 맵을 더해 보완한다.

## 4. 알고리즘: wall follow와 gap follow 병행

병행을 추천한다. 장애물이 없는 파이프 구간은 양쪽 벽 중앙을 따라가는 wall follow로 안정적으로 달리고, 전방에 장애물이 보이면 gap follow로 바꿔 피한 뒤 돌아온다. gap follow 하나만으로도 달릴 수는 있어서, 이것을 백업안으로 둔다.

| 방식 | 뿌리 | 강점 | 약점 | 쓸 곳 |
| --- | --- | --- | --- | --- |
| Wall follow (PID) | [Lab 3](https://github.com/f1tenth/f1tenth_lab3_template/tree/2c559dad05ac06d2352794e4e37ec243d95e4b5f) | 직선에서 부드럽고 튜닝이 직관적이다(Kp, Kd, 목표 거리, lookahead L). | 장애물을 모른다. 벽이 끊기면(파이프 끝, 카메라 구간 입구) 오작동한다. | 장애물 없는 파이프 구간 |
| Follow the Gap | [Lab 4](https://github.com/f1tenth/f1tenth_lab4_template/tree/68bda6b1346b741e3d10da68736ae47dbe7c6743) | 장애물 회피와 코너를 한 논리로 처리한다. | 직선에서 좌우로 흔들리기 쉽고, 파라미터가 많다(버블 반경, 최대 거리, 창 크기). | 장애물 구간, 백업 |
| 병행(제안) | 두 랩 + 모드 매니저 | 구간별로 강점만 쓴다. | 전환 순간에 조향이 튀 수 있다. 전환 로직을 따로 테스트해야 한다. | LiDAR 구간 전체 |

### Wall follow를 우리 트랙에 맞추기

- 한쪽 벽 대신 양쪽 벽의 중앙을 따른다. 오차는 (왼쪽 거리 − 오른쪽 거리)/2로 잡고, 각 쪽은 Lab 3의 두 빔(a, b) 삼각법으로 α와 D를 구한다.
- lookahead L을 써서 미래 거리 D(t+1) = D(t) + L·sinα 로 제어한다.
- 속도는 조향각 구간별로 나눈다. Lab 3의 시작값(10° 미만 1.5 m/s, 20° 미만 1.0 m/s, 그 이상 0.5 m/s)에서 더 낮게 시작한다.
- 한쪽 벽이 사라지면 남은 벽 하나만 기준으로 따라간다. Lab 3에서 문을 코너로 오인하던 것과 같은 문제다.

### Gap follow를 우리 트랙에 맞추기

1. 전처리: 전방 약 ±90°만 남기고, NaN/inf를 제거하고, 이동평균을 하고, 먼 값을 자른다(예: 3 m).
2. 가장 가까운 점 주변에 차폭을 반영한 safety bubble을 그린다.
3. disparity extender를 더한다. 거리가 급변하는 경계(박스 모서리)를 차 반폭만큼 넓혔서, 차가 들어갈 수 없는 틈을 없앤다. Lab 4의 팁(차가 들어갈 수 있는 틈인가)에 대한 답이다.
4. 가장 긴 틈을 찾고, 목표점은 맨 먼 점이 아니라 틈 중앙에 가까운 먼 점으로 고른다.
5. 목표점 각도를 조향각으로, 전방 거리를 속도로 바꾼다.

### 구간 1: 카메라 차선 추종

1. 화면 아래쪽 ROI만 자른다.
2. 노란색 임계처리(컨러면 HSV, 모노면 밝기)로 테이프 마스크를 만든다.
3. 필요하면 버드아이뷰(BEV)로 펼친다.
4. 히스토그램 또는 슬라이딩 윈도로 좌우 선을 찾고, 중심선의 횡방향 오차와 방향 오차를 구한다.
5. PD 제어(또는 전방 목표점 추종)로 조향각을 낸다. 한쪽 선만 보이면 차선 폭의 절반만큼 오프셋해서 따라간다.

아래는 네 모드 사이의 전환 규칙이다.

&#91;embedded content: 주행 모드 전환 · 4개 모드\]

모든 전환 조건에는 N프레임 연속 조건(히스테리시스)을 걸어 경계에서 모드가 깜빡이지 않게 한다. 구간 순서가 고정된 폐루프라서 LANE과 WALL 사이 전환은 한 바퀴에 두 번만 일어난다.

## 5. 시스템 아키텍처

Lab 3/4처럼 센서 토픽을 읽고 /drive를 내는 구조는 유지한다. 다만 제어기 셋의 명령 중 하나만 mode\_manager가 골라서 내보낸다. 그래서 제어기를 하나씩 따로 테스트할 수 있고, 팀원마다 노드 하나씩 맡기 쉽다.

&#91;embedded content: ROS 2 노드 구성 · 노드 9개\]

mode\_manager는 /scan\_filtered와 lane\_detector의 검출 여부도 함께 받아 모드를 판단한다. 드라이버 패키지 이름은 후보이며, 첫 주에 실제로 띄워 보고 확정한다.

- 카메라는 구간 1에서만 쓴다. LiDAR 구간에서 주황 박스를 색으로 찾아 회피 방향을 보조하는 것은 시간이 남으면 하는 확장이다.
- 수치는 노드마다 YAML 파라미터로 빼고, 안전형과 속도형 launch 파일 두 개를 둔다.

### 5.1 패키지 구성

직접 만드는 패키지는 5개로 나누고, 알고리즘은 ROS를 모르는 순수 Python 함수로 따로 쓴다. ROS 경험이 없는 팀원 3명은 numpy 함수만 작성하고, ROS 노드로 감싸고 통합하는 일은 ROS 경험자 한 명이 맡는다. 대상 환경은 Jetson Orin Nano Super, Ubuntu 22.04, ROS 2 Humble이다.

```text
~/2026AUTOLAB_team2/            레포 루트 = colcon 워크스페이스 루트
├── src/
│   ├── bringup/               launch, YAML(safe/fast), static TF, 드라이버 파라미터
│   ├── msgs/                  LaneState.msg (나중에 ObstacleArray.msg)
│   ├── perception/
│   │   ├── perception/core/      scan_utils.py, lane.py   ← rclpy import 금지
│   │   ├── perception/           scan_filter_node.py, lane_detector_node.py
│   │   └── test/
│   ├── control/
│   │   ├── control/core/         wall.py, gap.py, lane_ctrl.py   ← rclpy import 금지
│   │   ├── control/              wall_follow_node.py, gap_follow_node.py, lane_follow_node.py
│   │   └── test/
│   ├── mode_manager/          mode_manager_node.py (모드 판단 + AEB)
│   └── external/              vcs import (gitignore): ydlidar_ros2_driver, YDLidar-SDK, spinnaker_camera_driver, f1tenth_system
├── data/samples/              pytest용 작은 스캔(.npy)·이미지(.png), 커밋
├── bags/                      rosbag 원본, 커밋 안 함 (README에 다운로드 링크)
├── scripts/                   setup.sh, build.sh, record_bag.sh, extract_samples.py
├── docs/                      인터페이스 약속, 회의록, 발표 자료
├── .claude/                   팀 공용 slash command, settings
├── CLAUDE.md
├── dependencies.repos
├── .gitignore                 build/ install/ log/ bags/ src/external/
└── README.md
```

| 패키지 | 빌드 타입 | 담당(안) | 왜 따로 두나 |
| --- | --- | --- | --- |
| bringup | ament\_python | ROS 경험자 | launch와 파라미터가 한 곳에 있어야 시연 당일 값만 바꿔 달릴 수 있다. |
| msgs | ament\_cmake | ROS 경험자 | 커스텀 메시지는 CMake 빌드가 필요해서 Python 패키지와 섞을 수 없다. |
| perception | ament\_python | 팀원 C (비전) | 비전이 우리 팀의 ‘응용’ 포인트다. 나중에 카메라–LiDAR 융합 노드도 여기 더한다. |
| control | ament\_python | 팀원 A (gap), 팀원 B (wall), 팀원 C (lane) | 제어기마다 파일과 담당자가 달라 git 충돌이 거의 없다. |
| mode\_manager | ament\_python | ROS 경험자 | 차가 실제로 움직이는 명령이 나가는 유일한 곳이라 안전 로직과 함께 한 사람이 책임진다. |

**규칙**

1. core/ 안의 파일은 numpy와 OpenCV만 import한다. 예: `find_max_gap(ranges) -> (start, end)`, `lane_error(mask) -> (lateral, heading, valid)`.
2. 노드 파일은 메시지를 numpy 배열로 바꾸고 core 함수를 부른 뒤 결과를 publish만 한다. 노드 하나가 50줄을 넘지 않게 한다.
3. 팀원은 rosbag에서 뽑아 둔 스캔과 이미지(.npy, .png)로 pytest를 돌리며 개발한다. Ubuntu나 ROS가 없는 노트북에서도 가능하다.
4. 수치는 전부 YAML 파라미터로 받는다. 코드에 숫자를 직접 쓰지 않는다.
5. 외부 드라이버는 우리 repo에 복사하지 않고 .repos 파일(vcstool)로 버전을 고정해 받는다.

f1tenth\_system의 ackermann\_mux를 mode\_manager와 VESC 사이에 둔다. 그러면 조이스틱 데드맨 스위치가 자율주행보다 우선해서, 테스트 중 사고를 막는 마지막 안전장치가 된다.

## 6. 일정과 마일스톤

남은 기간은 약 5주다. Proposal 전에는 센서 구동과 시뮬레이션에, 이후에는 실차 주행과 통합에 집중한다. 마지막 10일은 통합, 튜닝, 리허설에만 쓴다.

&#91;embedded content: 일정 · 11/9–12/17\]

11/12과 11/19 분반 수업 시간은 센서 구동과 rosbag 수집에 쓴다. 카메라 차선 추종은 rosbag으로 오프라인 개발부터 시작해서, 실차 사용 시간이 LiDAR 작업과 겹치지 않게 한다.

## 7. 리스크와 역할 분담

가장 큰 리스크는 센서 드라이버 구동이 늦어져서 실차 테스트 시간이 부족해지는 것이다. 그래서 첫 주에 TEA와 카메라를 띄우고, rosbag을 떠서 오프라인 개발을 시작한다.

| 리스크 | 영향 | 대응 |
| --- | --- | --- |
| TEA 드라이버/네트워크 설정 지연 | LiDAR 구간 개발 전체가 밀린다. | 첫 주 최우선. 안 되면 조교에게 바로 문의한다. |
| LiDAR 높이가 파이프보다 높음 | 벽이 안 보여 wall follow가 아예 불가하다. | 파이프와 박스 높이를 실측하고, 브래킷을 3D 프린트로 다시 만든다. |
| 카메라가 모노이거나 조명이 바뀜 | 노란 테이프 검출이 흔들린다. | 노출 고정, 현장 사진으로 임계값 튜닝, 다른 시간대 rosbag으로 검증한다. |
| 모드 전환 시 조향이 튀 | 파이프 끝단이나 박스에 부딪힌다. | 히스테리시스(N프레임 연속 조건), 전환 직후 조향각 변화율 제한. |
| 모터 2종의 특성 차이 | 같은 명령에도 실제 속도가 다르다. | 수업에서 재는 값으로 모터별 속도 변환 게인을 따로 둔다. |
| 트랙/배점 미공지 | 후반에 전략을 바꿔야 할 수 있다. | 모든 수치를 YAML 파라미터로, 안전형과 속도형 launch 파일을 나눠 둔다(Lab 4 방식). |
| 실차 테스트 시간 부족 | 튜닝이 덜 된 채로 시연한다. | f1tenth\_gym\_ros 시뮬레이션과 rosbag 재생으로 알고리즘을 먼저 검증한다. |

**역할 분담(안)** — 팀원 수에 맞춰 합치거나 나눈다. ROS가 처음인 팀원은 노드 하나를 전담하면 구조를 가장 빨리 익힌다.

| 담당 | 맡는 것 | 결과물 |
| --- | --- | --- |
| 하드웨어 / 드라이버 | TEA, 카메라, VESC, 모터 2종 캨리브레이션, 장착 | /scan과 /image 토픽, 모터별 게인 |
| LiDAR 주행 | wall follow, gap follow 노드 구현과 튜닝 | 파이프 구간 회피 주행 |
| 카메라 비전 | 차선 검출과 차선 추종 제어 | 카메라 구간 주행 |
| 통합 / 문서 | 모드 매니저, AEB, launch 파일, 발표와 보고서 | 전체 트랙 완주, Proposal과 최종 자료 |

## 8. 다음 할 일과 열린 질문

이번 주에 할 일은 두 센서를 ROS 2에서 띄우고 현장 데이터를 확보하는 것이다. 알고리즘 작업은 그 뒤에 바로 시작할 수 있다.

- [ ] TEA를 ydlidar\_ros2\_driver로 띄우고 /scan의 angle\_min, angle\_max, angle\_increment, frame\_id를 기록한다.
- [ ] 카메라 정확한 모델명(컨러/모노)과 렌즈 초점거리를 확인하고, Spinnaker 드라이버로 영상을 띄운다.
- [ ] 트랙에서 파이프 높이와 구간 폭을 재고, LiDAR 장착 높이를 정한다.
- [ ] 현장에서 수동 주행으로 /scan과 영상을 rosbag으로 떠둔다.
- [ ] f1tenth\_gym\_ros에서 Lab 3/4 노드를 먼저 완성해 둔다.
- [ ] Proposal용으로 역할 분담을 확정한다.

**열린 질문**

- 우리 분반에서 배운 내용 중 무엇을 “응용”으로 내세울지? (예: PID, 비전, 모터 모델링)
- 차량 컴퓨터와 ROS 2 배포판은 무엇인가?
- 팀원은 몇 명이고, 누가 ROS 경험이 있는가?
- 장애물의 크기, 개수, 배치는 시험마다 바뀌는가?
- 배점이 완주 중심인가, 랩타임도 보는가?

**출처**

- 자동차공학실험 「Proposal 및 최종 시연 안내」(2026.11.05) 강의 자료, FLIR 카메라 사양 슬라이드
- [f1tenth\_lab3\_template (Wall Following)](https://github.com/f1tenth/f1tenth_lab3_template/tree/2c559dad05ac06d2352794e4e37ec243d95e4b5f)
- [f1tenth\_lab4\_template (Follow the Gap)](https://github.com/f1tenth/f1tenth_lab4_template/tree/68bda6b1346b741e3d10da68736ae47dbe7c6743)
- [YDLIDAR TEA 사양 (판매처 사양표)](https://aifitlab.com/collections/ydlidra-lidar/products/ydlidar-tea-lidar)
- Hokuyo UST-10LX 수치는 비교용 근사치다. 사양서를 따로 열어보지 않았다.

## 9. 구축 인계 메모 (Claude Code 세션용)

이 절만 읽어도 구축을 시작할 수 있게, 이 문서와 대화에서 정한 내용을 모았다. 레포는 `~/2026AUTOLAB_team2`에 이미 생성되어 있고, 레포 루트가 곧 colcon 워크스페이스 루트다(패키지는 `src/` 아래). 폴더 구조는 5.1을 따른다.

### 9.1 확정 사항

| 항목 | 내용 |
| --- | --- |
| 팀 | 한양대 자동차공학실험 2조, 4명. ROS 2 경험자는 1명(이명섭). 나머지 3명은 ROS, Ubuntu, git 모두 처음. |
| 일정 | Proposal 발표 11/26(7분 + 질의 5분), 최종 시연 12/17 |
| 미션 | 폐루프 반시계 방향. 구간 1(약 1/4): 좌우 노란 테이프 차선 추종, 벽 없음. 구간 2(약 3/4): 덕트 파이프 벽 사이 주행 + 주황 박스 장애물 회피 |
| 평가 | 완주가 최우선, 랩타임으로 순위를 가른다. 분반 수업 내용 응용 필수(팀은 비전을 응용 포인트로 삼음) |
| 미정 | 장애물 크기·개수·배치, 트랙 사양, 배점 세부. 그래서 숫자는 전부 파라미터로 둔다. |
| 차량 컴퓨터 | Jetson Orin Nano Super, Ubuntu 22.04, ROS 2 Humble |
| ROS 도메인 | `ROS_DOMAIN_ID=2` (2조). 같은 네트워크의 다른 팀과 토픽이 섞이지 않게 한다. |
| LiDAR | YDLIDAR TEA (Hokuyo 10LX 대체, 예산 문제). 이더넷, 12 V, 시야 300°, 0.05–25 m, 10–30 Hz |
| 카메라 | FLIR BFS-23S3 (Sony IMX392, 1920×1200, 글로벌 셔터, C-mount, 최대 163 FPS). 컨러/모노 여부와 렌즈는 미확인 |
| 모터 | 기본 모터 사용 금지, 수업에서 측정한 모터 2종만 허용 |
| 전략 | SLAM·맵 없이 reactive 주행. 비전–LiDAR 융합과 모델 fine-tuning은 완주를 확보한 뒤의 확장 과제. 12/3까지 한 바퀴 완주가 안 되면 확장은 포기한다. |

### 9.2 주행 로직

모드는 LANE, WALL, GAP, STOP 네 개이고, mode\_manager가 이 중 하나의 명령만 /drive로 내보낸다(4장 다이어그램 참고).

- **WALL (LiDAR 구간 기본)**: 양쪽 벽 중앙 추종 PID. 오차 e = (d\_left − d\_right)/2. 각 쪽 거리는 Lab 3의 두 빔(a, b) 삼각법으로 α와 D를 구하고, lookahead를 적용한다: D(t+1) = D(t) + L·sinα. 한쪽 벽만 보이면 그 벽만 따라간다.
- **장애물 판정 (매 스캔 클러스터링, 맵 아님)**: 인접 점 간 거리가 breakpoint 임계값(거리 비례 적응형 권장)을 넘으면 끊어서 클러스터를 만든다. 길고 좌우 벽에 이어진 클러스터는 파이프 벽이고, 짧고 고립된 클러스터가 전방 통로(폭 = 차폭 + 여유) 안에 있으면 장애물이다. 단순히 전방 사각형 안에 점이 있는지만 보면 코너의 바깥 벽을 장애물로 오인하므로 쓰지 않는다.
- **WALL → GAP**: 장애물 클러스터가 전방 d\_obs 이내에 N프레임 연속 보일 때.
- **GAP**: 전방 ±90°만 사용, NaN/inf 제거, 이동평균, 최대 거리 자르기(예: 3 m) → 가장 가까운 점에 safety bubble → disparity extender(거리 급변 경계를 차 반폭만큼 확장) → 최대 틈 → 틈 중앙에 가까운 먼 점을 목표로 선택 → 조향각과 속도 계산.
- **GAP → WALL**: 전방 통로가 비었고, 장애물이 차 옆을 완전히 지나간 뒤 N프레임. 너무 일찍 복귀하면 옆의 박스가 벽 거리를 왜곡해 조향이 튀다.
- **WALL → LANE**: 양쪽 벽이 사라지고 노란 테이프가 검출될 때. 카메라는 구간 1의 보조가 아니라 유일한 주행 센서다. lane follow는 혼자서 약 1/4 바퀴를 완주할 수 있어야 한다.
- **LANE → WALL**: 양쪽 파이프가 N프레임 연속 감지될 때.
- **STOP**: TTC 기반 AEB. 모든 모드보다 우선하고, 해제되면 이전 모드로 돌아간다. LANE 모드에서도 LiDAR는 AEB용으로 켜 둔다.
- 모든 전환에 히스테리시스를 걸고, 전환 직후에는 조향각 변화율을 제한한다.
- 차선 검출은 고전 비전으로 시작한다: 하단 ROI → 노란색 임계처리(컨러면 HSV, 모노면 밝기) → (선택) BEV → 히스토그램/슬라이딩 윈도 → 횡방향·방향 오차 → PD. 한쪽 선만 보이면 차선 폭의 절반만큼 오프셋한다. 노출과 화이트밸런스는 고정한다.

### 9.3 인터페이스 약속 (초안)

팀원 3명이 따로 코드를 짜도 합쳤을 때 맞물리도록, 아래 약속을 먼저 코드로 고정한다. 패키지 이름에는 접두사를 붙이지 않는다(bringup, msgs, perception, control, mode\_manager). 외부 패키지와 이름만 겹치지 않으면 된다.

**좌표계**: scan\_filter를 거친 뒤에는 REP-103을 따른다. x는 전방, y는 왼쪽, 각도 0은 정면, 반시계 방향이 +다. TEA 장착 방향 보정(yaw 오프셋, 좌우 반전)은 scan\_filter에서만 한다. core 함수는 이 표준 좌표만 가정한다.

| 토픽 | 타입 | 발행 → 구독 |
| --- | --- | --- |
| /scan | sensor\_msgs/LaserScan | ydlidar\_ros2\_driver → scan\_filter |
| /scan\_filtered | sensor\_msgs/LaserScan | scan\_filter → wall\_follow, gap\_follow, mode\_manager |
| /image\_raw | sensor\_msgs/Image | spinnaker\_camera\_driver → lane\_detector |
| /lane\_state | msgs/LaneState | lane\_detector → lane\_follow, mode\_manager |
| /drive\_wall, /drive\_gap, /drive\_lane | ackermann\_msgs/AckermannDriveStamped | 각 제어기 → mode\_manager |
| /drive | ackermann\_msgs/AckermannDriveStamped | mode\_manager → ackermann\_mux → VESC |
| /mode | std\_msgs/String | mode\_manager → 디버깅·rosbag용 |

`msgs/LaneState.msg` 초안:

```text
std_msgs/Header header
bool    valid            # 차선을 발견했는가
float32 lateral_error    # m, 차선 중심 대비 차량 위치, 왼쪽 +
float32 heading_error    # rad, 차선 방향 대비 차량 방향, 반시계 +
uint8   num_lines        # 0, 1, 2 (보이는 테이프 선 수)
```

**core 함수 시그니처 (초안)** — numpy 배열 입출력, rclpy import 없음, 파라미터는 dataclass나 dict로 받는다.

```python
# perception/core/scan_utils.py
normalize_scan(ranges, angle_min, angle_inc, yaw_offset, flip) -> (ranges, angles)
crop_fov(ranges, angles, fov_deg) -> (ranges, angles)
cluster_scan(ranges, angles, break_dist, break_ratio) -> list[Cluster]   # Cluster: idx_start, idx_end, points(N,2), length
find_obstacles(clusters, corridor_width, d_obs, max_obstacle_len) -> list[Cluster]

# perception/core/lane.py
lane_mask(img, params) -> mask
lane_error(mask, params) -> (lateral_error, heading_error, valid, num_lines)

# control/core/wall.py
wall_distance(ranges, angles, side, theta_deg, lookahead) -> (dist, alpha)
center_error(d_left, d_right) -> float
class PID: step(error, dt) -> float
speed_from_steer(steer, table) -> float

# control/core/gap.py
preprocess(ranges, angles, max_range, window) -> ranges
safety_bubble(ranges, angles, radius) -> ranges
disparity_extend(ranges, angles, threshold, half_width) -> ranges
find_max_gap(ranges) -> (start, end)
best_point(ranges, start, end) -> idx

# control/core/lane_ctrl.py
lane_steer(lateral_error, heading_error, params) -> float
```

**레포 규칙**

- 빌드는 레포 루트에서 `colcon build --base-paths src --symlink-install`로 한다(`scripts/build.sh`).
- ROS 도메인은 2로 고정한다. launch와 `scripts/record_bag.sh`는 직접 지정하고, 터미널에서는 `export ROS_DOMAIN_ID=2`를 먼저 실행한다. 구동 절차는 `FULLSTACK.md`에 있다.
- core/에는 numpy와 OpenCV만 쓴다. ROS 노드는 변환, core 호출, publish만 하며 50줄 안팎으로 유지한다.
- 수치는 전부 `bringup/config/safe.yaml`, `fast.yaml` 파라미터로 받는다.
- 외부 드라이버는 `dependencies.repos` + `vcs import src/external < dependencies.repos`로 받고, 수정하지 않는다.
- rosbag은 커밋하지 않는다. 테스트용 샘플만 `scripts/extract_samples.py`로 뽑아 `data/samples/`에 커밋한다.
- git: main 보호, 1인 1브랜치, PR 1회 승인 후 병합. 초보 팀원은 VS Code git UI로 작업한다.
- ackermann\_mux를 mode\_manager와 VESC 사이에 두어 조이스틱 데드맨이 항상 자율주행보다 우선하게 한다.

### 9.4 CLAUDE.md 초안

레포 루트에 그대로 두고 팀원 모두가 같은 규칙으로 Claude Code를 쓰게 한다.

```markdown
# 2026AUTOLAB_team2 — 자동차공학실험 2조 자율주행

## 환경
- 차량: Jetson Orin Nano Super, Ubuntu 22.04, ROS 2 Humble
- 센서: YDLIDAR TEA(이더넷), FLIR BFS-23S3(Spinnaker), VESC
- 레포 루트 = colcon 워크스페이스 루트. 패키지는 src/ 아래.

## 빌드·실행
- 터미널마다 먼저: export ROS_DOMAIN_ID=2
- 빌드: ./scripts/build.sh  (= colcon build --base-paths src --symlink-install)
- 환경: source install/setup.bash
- 실행: ros2 launch bringup race.launch.py profile:=safe   (safe | fast)
- 테스트: python3 -m pytest src/perception/test src/control/test

## 구조
- bringup: launch, config/safe.yaml, config/fast.yaml, static TF
- msgs: LaneState.msg
- perception: scan_filter, lane_detector
- control: wall_follow, gap_follow, lane_follow
- mode_manager: LANE/WALL/GAP/STOP 선택 + AEB, /drive 발행
- src/external: vcs import로 받는 외부 드라이버. 절대 수정하지 말 것.

## 규칙 (반드시 지킬 것)
1. 알고리즘은 <pkg>/<pkg>/core/ 에 순수 함수로 작성한다. core/ 에서 rclpy import 금지. numpy, OpenCV만 사용.
2. ROS 노드는 메시지 ↔ numpy 변환, core 호출, publish만 한다. 50줄 안팎.
3. 숫자를 코드에 직접 쓰지 않는다. 모두 ROS 파라미터로 선언하고 config/*.yaml에 값을 둔다.
4. 스캔 좌표는 REP-103(x 전방, y 왼쪽, 각도 0 = 정면, 반시계 +). 장착 보정은 scan_filter에서만.
5. 토픽 이름과 메시지는 docs/interfaces.md의 약속을 따른다. 바꾸려면 먼저 문서를 고친다.
6. core 함수를 추가·변경하면 data/samples/ 를 쓰는 pytest를 함께 작성한다.
7. bags/ 와 큰 파일은 커밋하지 않는다.

## 팀원 도움 원칙
- 팀원 대부분은 ROS·Ubuntu·git이 처음이다. 명령어는 복사해 바로 실행할 수 있게 주고, 무엇을 하는지 한 줄로 설명한다.
- 한 번에 한 패키지, 한 파일만 바꾼다. 다른 팀원 담당 파일은 건드리지 않는다.
```

### 9.5 다음 세션의 첫 작업 순서

1. 레포 뼈대: 폴더, `.gitignore`, `README.md`, `CLAUDE.md`(9.4), `docs/interfaces.md`(9.3 내용), `dependencies.repos`, `scripts/build.sh`, `scripts/setup.sh`
2. 패키지 골격: `msgs`(ament\_cmake, LaneState), 나머지는 ament\_python. 각 패키지에 `core/`와 `test/`, 9.3의 함수를 빈 함수(stub)와 docstring으로 만든다.
3. bringup: 드라이버(TEA, 카메라, VESC + ackermann\_mux)와 static TF를 띄우는 launch, `safe.yaml`/`fast.yaml`
4. Orin에서 센서 구동 확인: YDLidar-SDK가 TEA를 지원하는지, 고정 IP, /scan의 angle\_min/max/increment와 frame\_id 기록. Spinnaker arm64 설치, 카메라 컨러/모노와 렌즈 확인
5. `scripts/record_bag.sh`와 `scripts/extract_samples.py`를 만들고, 트랙에서 수동 주행 rosbag을 수집해 샘플을 뽑는다.
6. 팀원 배정: gap(팀원 A), wall + 클러스터링(팀원 B), lane(팀원 C)의 core 함수. 개발 PC에서 f1tenth\_gym\_ros로 먼저 검증한다.
7. 남은 확인 사항: 파이프 높이와 LiDAR 장착 높이, 트랙 폭, 모터 2종별 ERPM 게인과 서보 오프셋
