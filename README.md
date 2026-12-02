# 2026AUTOLAB_team2

한양대학교 미래자동차공학과 2026 자동차공학실험 2조. RoboRacer 자율주행.

폐루프 트랙 한 바퀴를 맵 없이 센서에 바로 반응해서 달린다. 카메라로 본 노란 테이프를 LiDAR 와 같은 "벽"으로 바꿔 360° 가상 스캔 `/scan_int` 를 만들고, 차선 구간과 장애물 구간을 포함한 전 구간을 그 위의 gap follow 하나로 달린다 (11/26 결정). 차선 waypoint 추종(고전 검출 + 학습 모델)은 `/scan_int` 가 끊겼을 때의 백업이다. 최종 시연은 12/17이다. 전략과 일정은 [미션 계획서](docs/mission_plan.md)에 있다.

## 팀원: 내 함수 구현하기

Ubuntu나 ROS가 없어도 된다. Python만 있으면 시작할 수 있다.

```bash
git clone https://github.com/leemyungsub324/2026AUTOLAB_team2.git   # 레포를 받는다
cd 2026AUTOLAB_team2
pip install -r requirements-dev.txt                                  # numpy, OpenCV, pytest 설치
python3 -m pytest                                                    # 전체 테스트 실행
```

| 담당 | 파일 | 함수 | 내 테스트 |
| --- | --- | --- | --- |
| 라이다 | `src/control/control/core/gap.py` | `preprocess`, `safety_bubble`, `disparity_extend`, `find_max_gap`, `best_point` | `python3 -m pytest src/control/test/test_gap.py` |
| 라이다 | `src/control/control/core/wall.py` | `wall_distance`, `center_error`, `PID` | `python3 -m pytest src/control/test/test_wall.py` |
| 라이다 | `src/perception/perception/core/scan_utils.py` | `cluster_scan`, `find_obstacles` | `python3 -m pytest src/perception/test/test_scan_utils.py` |
| 카메라 | `src/perception/perception/core/lane.py` | `lane_mask`, `lane_waypoints` | `python3 -m pytest src/perception/test/test_lane.py` |
| 카메라 | `src/control/control/core/lane_ctrl.py` | `pure_pursuit` | `python3 -m pytest src/control/test/test_lane_ctrl.py` |
| 하드웨어·컨트롤 | `tools/motor_sim/limits.py` | `v_max`, `a_max` | `python3 -m pytest tools/motor_sim` |
| 하드웨어·컨트롤 | `gap.py`, `wall.py` | `speed_from_front`, `speed_from_steer` | 위의 `test_gap.py`, `test_wall.py` |

**지금 주행(GAP 하나로 전 구간)에 꼭 필요한 것**은 `scan_utils.py` 두 함수, `gap.py` 다섯 함수, `speed_from_front` 다. 이것만 채워지면 시뮬레이터에서 차가 움직인다. `wall.py` 와 `speed_from_steer` 는 `use_wall: true` 로 바꿀 때만 쓰고, 카메라 함수는 LANE 백업과 학습 라벨에 쓴다. 담당별 순서는 [TODO/1126_LIDAR.md](TODO/1126_LIDAR.md), [1126_CONTROL.md](TODO/1126_CONTROL.md), [1126_CAMERA.md](TODO/1126_CAMERA.md).

하드웨어·컨트롤 담당은 함수 외에 [mount.yaml](src/bringup/config/mount.yaml), `vesc.yaml`, `motor_3300.yaml` 의 실측값과 `safe.yaml`, `fast.yaml` 의 속도·가속 한계를 맡는다. 치수의 출처는 [하드웨어 문서](docs/hardware.md)에 있다.

구현 방법은 각 함수의 docstring에 있다. `raise NotImplementedError(...)` 줄을 지우고 작성한다. Claude Code를 쓴다면 `/check` 로 테스트 결과를 쉬운 말로 설명받을 수 있다.

테스트 결과 읽는 법:

- `xfailed`: 아직 구현 안 함. 시작할 때는 전부 이 상태다.
- `xpassed`: 구현했고 통과.
- `failed`: 구현했는데 기대와 다르다. 메시지를 읽고 고친다. 목표는 failed 0개다.

코드를 올리는 법: 내 브랜치를 만들고, VS Code의 소스 제어 탭에서 커밋한 뒤, GitHub에서 PR을 연다. 한 명이 승인하면 병합한다.

### 이번 주 할 일과 작업 환경

함수 구현 말고 해야 할 일(데이터 수집, 학습, 시뮬레이터, 보정)은 [TODO/](TODO/) 에 담당별로 있다.

| 문서 | 내용 |
| --- | --- |
| [week12_CAMERA.md](TODO/week12_CAMERA.md) | rosbag 녹화 → BEV·waypoint 라벨 → PyTorch 학습 → 차에서 모델 실행 |
| [week12_LIDAR.md](TODO/week12_LIDAR.md) | 지금 파이프라인, 벽/장애물 클러스터링, wall·gap 플래닝, f1tenth_gym 시뮬레이터 검증 |
| [week12_MOTOR_CONTROL.md](TODO/week12_MOTOR_CONTROL.md) | VESC Tool, 서보 센터, ERPM 게인, 조향 한계, 모터 비교표 |
| [week13_CONTROL.md](TODO/week13_CONTROL.md) | 11/24 bag 분석, odom 부호와 AEB, 모터 스톨, 직진, lookahead |
| [week13_rosbag.md](TODO/week13_rosbag.md) | 13주차 rosbag 수집 |
| [1126_LIDAR.md](TODO/1126_LIDAR.md), [1126_CONTROL.md](TODO/1126_CONTROL.md), [1126_CAMERA.md](TODO/1126_CAMERA.md), [1126_INTEGRATION.md](TODO/1126_INTEGRATION.md) | 11/26 시뮬레이터 연결 후, 차가 움직이려면 채워야 할 함수 (담당별) |
| [vscode_ubuntu.md](TODO/vscode_ubuntu.md), [vscode_wsl.md](TODO/vscode_wsl.md) | 노트북 VS Code로 젯슨에 접속하고 비밀번호 없이 git push 하기 |

카메라 담당은 IRCV 3주차 `camsim/real.py`, `camsim/pure_pursuit.py` 가 같은 일을 한다. 좌표 변환은 `perception/core/camera.py` 에 이미 있다.

읽을거리: [Lab 3 Wall Following](https://github.com/f1tenth/f1tenth_lab3_template/tree/2c559dad05ac06d2352794e4e37ec243d95e4b5f), [Lab 4 Follow the Gap](https://github.com/f1tenth/f1tenth_lab4_template/tree/68bda6b1346b741e3d10da68736ae47dbe7c6743), [부호와 토픽 약속](docs/interfaces.md)

## 빌드와 실행

Ubuntu 22.04와 ROS 2 Humble이 필요하다.

```bash
# 2조의 ROS 도메인. 터미널마다 먼저 실행한다
export ROS_DOMAIN_ID=2

# 개발 PC: 우리 패키지만 빌드
./scripts/build.sh --packages-up-to bringup
source install/setup.bash      # zsh는 setup.zsh

# 시뮬레이터(f1sim_ms 시연 트랙)에 우리 노드 붙이기. 시뮬레이터를 도메인 2로 먼저 띄운다 (SIM_STACK.md)
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true

# 차량 풀스택: 드라이버까지 전부
./scripts/setup.sh             # 처음 한 번
./scripts/build.sh
source install/setup.bash
ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907
```

차의 Jetson 에서는 위 마지막 세 줄 대신 단축 명령 `race` 를 쓴다. 기존 `f110`(f1tenth 기본 스택)과는 **동시에 켜지 않는다**. 두 명령의 내용과 다른 Jetson 에 `race` 를 만드는 법은 [FULLSTACK.md](FULLSTACK.md#단축-명령-race-와-f110).

풀스택 구동 절차와 문제 해결은 [FULLSTACK.md](FULLSTACK.md), 시뮬레이터는 [SIM_STACK.md](SIM_STACK.md) 에 있다. 시뮬레이터용 numpy 2 를 `~/.local` 에 깐 개발 PC에서는 우리 launch 앞에 `PYTHONNOUSERSITE=1` 을 붙인다 (이유는 SIM_STACK.md). 차를 처음 올릴 때는 [차량 구동 체크리스트](docs/car_bringup.md)를 순서대로 따른다.

**ROS 도메인**: 2조는 `ROS_DOMAIN_ID=2` 를 쓴다. 같은 네트워크의 다른 팀과 토픽이 섞이지 않게 하기 위해서다. launch와 `record_bag.sh` 는 이 값을 직접 지정하고, `ros2 topic`, rviz, 시뮬레이터는 터미널 값을 따른다. 매번 치기 번거로우면 `echo 'export ROS_DOMAIN_ID=2' >> ~/.bashrc` (zsh는 `~/.zshrc`).

| launch 인자 | 값 | 뜻 |
| --- | --- | --- |
| `profile` | `safe`, `fast`, `sim`, `autolab` | 파라미터 프로필. `safe.yaml` 위에 덮어쓴다. `sim` 은 f1sim_ms 파이프 맵, `autolab` 은 시연 트랙 시뮬레이터 |
| `mount_tf` | `true`, `false` | base_link → laser, camera static TF 를 낸다. 시뮬레이터에서 `true`. 실차는 `drivers.launch.py` 가 낸다 (`stack`) |
| `force_mode` | `AUTO`, `WALL`, `GAP`, `LANE` | 모드 고정. 제어기 하나만 시험할 때 쓴다. AEB는 항상 동작한다. `AUTO` 는 지금 GAP (`use_wall: false`) |
| `motor` | `3300`, `4100` | 모터별 게인. 기본값 3300 kV (`race`, `drivers`) |
| `use_model` | `true`, `false` | waypoint 모델 사용. 기본값 false = 고전 검출만 (`race`, `stack`) |
| `model_dir` | 폴더 | `model.onnx`, `meta.json` 위치. 기본값 `models/current` |
| `use_camera` | `true`, `false` | 카메라 드라이버 사용 여부 (`race`, `drivers`) |
| `camera_serial` | 숫자 | 카메라 시리얼. 이 차는 `25320907` (`race`, `drivers`) |

**조이스틱**: 아무것도 안 누르면 정지, LB를 누르면 수동, RB를 누르고 있는 동안만 자율주행이다. 주의할 점은 [체크리스트](docs/car_bringup.md#4-vesc와-조이스틱)에 있다.

## 구조

```text
/scan → scan_filter → /scan_filtered ─┬──────────────────────────────→ mode_manager (AEB, 장애물 판단)
                                      └→ local_grid → /scan_int ─┬→ wall_follow → /drive_wall ┐
/flir_camera/image_raw → lane_detector ─ /tape_points ─↗         └→ gap_follow  → /drive_gap  ┼→ mode_manager → /drive → ackermann_mux → VESC
                              └ /lane_state → lane_follow → /drive_lane (백업: /scan_int 가 끊겼을 때) ┘
```

전 구간을 `/scan_int`(LiDAR + 카메라 테이프를 합친 360° 가상 스캔) 위의 gap follow 로 달린다 (`safe.yaml` 의 `use_wall: false`, 11/26 결정).
시뮬레이터에서 wall follow 는 급한 굽은 곳과 90° 테이프 코너를 넘지 못했다. `use_wall: true` 로 바꾸면 예전처럼 WALL 기본 + 장애물 때 GAP 이다.
LANE 은 local_grid 가 죽어 `/scan_int` 가 끊겼을 때만 쓴다. AEB 는 실제 LiDAR `/scan_filtered` 만 본다.
자세한 실행 순서와 파라미터는 [docs/reactive.md](docs/reactive.md). bag 으로 테이프 → 벽 변환만 보려면 `tape_replay.launch.py` (같은 문서 1절).

| 패키지 | 하는 일 |
| --- | --- |
| [`bringup`](src/bringup/README.md) | launch 파일과 파라미터 (`config/`) |
| [`msgs`](src/msgs/README.md) | `LaneState` 메시지 |
| [`perception`](src/perception/README.md) | 스캔 정규화, 카메라 → BEV, 차선 검출, 테이프 벽 점, waypoint 모델 추론 |
| [`local_grid`](src/local_grid/README.md) | LiDAR 점과 테이프 점을 기억해 360° 가상 스캔 `/scan_int` 를 만든다 |
| [`control`](src/control/README.md) | wall, gap, lane 제어기 |
| [`mode_manager`](src/mode_manager/README.md) | 모드 선택과 AEB. 차로 나가는 명령은 여기서만 나온다 |
| [`tools/motor_sim`](tools/motor_sim/README.md) | 모터(kV)·기어비별 v_max, a_max, 랩타임 비교표. ROS 없이 돈다 |
| [`training`](training/README.md) | waypoint 모델 학습 절차 (ROS 패키지 아님) |
| `TODO` | 담당별 이번 주 할 일과 작업 환경 설명서 (코드 아님) |
| `external` | 외부 드라이버. `dependencies.repos` 로 받고 수정하지 않는다 (커밋 안 함) |

알고리즘은 `core/` 폴더의 순수 함수로 작성하고, ROS 노드는 메시지를 옮기기만 한다. 규칙은 [CLAUDE.md](CLAUDE.md)에 있다.

## 데이터

rosbag 원본은 커밋하지 않고 `bags/` 에 둔다. 녹화는 `./scripts/record_bag.sh <camera|lidar|motor|all> <이름>` 으로 하고, 공유 드라이브에 올린 뒤 링크를 여기에 적는다 (11/19 첫 수집). 테스트용 샘플은 [data/samples](data/samples/README.md)에 있다.
