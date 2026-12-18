# 2026AUTOLAB_team2

[![Architecture diagram](https://gitdiagram.com/diagram-badge.svg)](https://gitdiagram.com/leemyungsub324/2026autolab_team2?utm_source=readme&utm_medium=badge)

한양대학교 미래자동차공학과 2026 자동차공학실험 2조 **데굴데굴** 팀. RoboRacer 자율주행.

<p align="center"><img src="resources/photos/final_car_front_2026-12-17.jpg" alt="데굴데굴 팀 최종 차량" width="480"></p>

폐루프 트랙을 맵 없이 센서에 바로 반응해서 달린다. 카메라 구간은 노란 테이프 차선의 waypoint 를 따라가고(고전 검출 + 학습 모델), LiDAR(덕트) 구간은 DWA 로 계획한다 (wall/gap 도 고를 수 있다). 모드 전환과 AEB 는 `mode_manager` 한 곳에서 한다. 전략과 계획은 [미션 계획서](docs/mission_plan.md).

## 팀

**팀 이름: 데굴데굴** (2조)

| 이름 | 담당 | 이메일 |
| --- | --- | --- |
| 이명섭 (팀장) | 아키텍처, 통합, HW 설계, mode_manager | leemyungsub@hanyang.ac.kr |
| 문승현 | 카메라, 차선 인지 | ae2024008622@hanyang.ac.kr |
| 안동현 | LiDAR, DWA 경로 계획 | andh0620@hanyang.ac.kr |
| 임상원 | 구동계, VESC, PID | kuk0513@hanyang.ac.kr |

최종 발표자료: [PPTX](resources/presentation/2026_자동차공학실험-데굴데굴.pptx), [PDF](resources/presentation/2026_자동차공학실험-데굴데굴.pdf)

## 구현 알고리즘

| 구간·기능 | 알고리즘 | 코드 |
| --- | --- | --- |
| 카메라 구간 (차선) | 카메라 영상 → BEV 변환 → HSV 노란 차선 검출 → waypoint, U-Net 모델 waypoint 와 함께 써서 Pure Pursuit 로 추종 | `src/perception`, `src/control` |
| LiDAR 구간 (덕트) | DWA(Dynamic Window Approach)의 Ackermann 판: 차가 실제로 그릴 수 있는 원호를 2단으로 펼쳐 차체가 지나갈 길의 여유 거리·진행 거리로 점수를 매겨 목표점을 고른다. 코스 기억(`course:=cw/ccw`)으로 방향을 보조. 대안으로 Wall Following(PID), Follow the Gap | `src/local_planner`, `src/control` |
| 모드 전환·안전 | 센서 상태로 LANE/WALL/GAP/STOP/RECOVER 선택, AEB(자동 긴급 제동), 조향 안전 필터, 속도 램프 | `src/mode_manager` |

## 최종 결과 (2026-12-17 시연)

| 시도 | 3바퀴 기록 |
| --- | --- |
| 1차 | 44초 |
| **2차** | **43초** |

**전체 1등.** 발표와 시연이 모두 끝났고, 지금 `main` 이 확정된 최종 버전이다. 확정된 값과 마지막 주 변경은 [docs/final_2026-12-17.md](docs/final_2026-12-17.md).

| 무엇 | 최종 구성 |
| --- | --- |
| 프로필 | `fast` (전체 상한 4.0 m/s, 카메라 구간 2.0 m/s) |
| LiDAR 구간 | DWA (`planner:=dwa`), 트랙 방향 `course:=ccw` 또는 `cw` |
| 카메라 구간 | 고전 검출 + U-Net v1 ([학습 결과](training/week13/RESULTS_1201.md)) |
| 구동 | 3300 kV, 피니언 13T, ERPM 게인 4200, 조향 한계 ±25° |
| 시뮬레이터 | `autolab_track` 에서 AUTO 3바퀴 연속 완주 (12/2, [SIM_STACK.md](SIM_STACK.md)) |

## 빠르게 시작하기

| 하려는 것 | 볼 문서 |
| --- | --- |
| 차를 띄워 달리기 | **[FULLSTACK.md](FULLSTACK.md)** |
| 차 없이 시뮬레이터로 시험 | [SIM_STACK.md](SIM_STACK.md) |
| 차를 처음 올리기, 보정 | [docs/car_bringup.md](docs/car_bringup.md) |
| 토픽 이름, 좌표 부호, 메시지 | [docs/interfaces.md](docs/interfaces.md) |
| 시연 결과, 확정된 값 | [docs/final_2026-12-17.md](docs/final_2026-12-17.md) |

```bash
export ROS_DOMAIN_ID=2                     # 2조 도메인. 터미널마다 먼저
./scripts/build.sh                         # 빌드 (개발 PC 는 --packages-up-to bringup)
source install/setup.bash                  # zsh는 setup.zsh
# 실차 전체 (최종 구성. 시계 방향이면 course:=cw)
ros2 launch bringup race.launch.py profile:=fast planner:=dwa course:=ccw camera_serial:=25320907 use_model:=true model_dir:=models/unet_v1
python3 scripts/live_watch.py              # 다른 터미널: 주행 상태를 0.5초마다
python3 -m pytest                          # 테스트 (ROS 없이 돈다)
```

- 처음 받은 PC 에서는 빌드 전에 `./scripts/setup.sh` 를 한 번 실행한다 (외부 드라이버·의존성 설치).
- 학습한 차선 모델(`models/unet_v1`)은 용량 때문에 레포에 넣지 않고 팀 공유 드라이브로 주고받는다 ([training/README.md](training/README.md)). 모델 없이 돌리려면 위 launch 명령에서 `use_model:=true model_dir:=models/unet_v1` 을 빼면 된다 (기본값 `use_model:=false` = 고전 차선 검출만).
- 차 없이 확인하려면 `python3 -m pytest` (Python 만 있으면 된다) 또는 [SIM_STACK.md](SIM_STACK.md) 의 시뮬레이터를 쓴다.

차의 Jetson 에서는 단축 명령 `race` 를 쓴다. 기존 `f110`(f1tenth 기본 스택)과는 **동시에 켜지 않는다** ([FULLSTACK.md](FULLSTACK.md#한눈에-보기)).

<details>
<summary>단축 명령과 스크립트가 대신 하는 ROS 명령</summary>

자주 쓰는 일을 스크립트로 묶었다. 각 스크립트는 아래 원래 명령을 차례로 실행하고, 실수하기 쉬운 부분(도메인, 빌드 옵션, 남은 노드, 녹화 토픽)을 대신 맞춘다. 자세한 설명은 FULLSTACK.md 의 각 절 토글에 있다.

| 단축 | 원래 명령 | 대신 맞춰 주는 것 |
| --- | --- | --- |
| `race` (Jetson alias) | `cd ~/2026AUTOLAB_team2 && source install/setup.bash && export ROS_DOMAIN_ID=2 && ros2 launch bringup race.launch.py camera_serial:=25320907` | 워크스페이스, 도메인, 카메라 시리얼 (프로필·계획기는 기본 fast + dwa) |
| [`scripts/build.sh`](scripts/build.sh) | `source /opt/ros/humble/setup.bash && colcon build --base-paths src --symlink-install --packages-skip f1tenth_stack` | 쓰지 않는 f1tenth_stack 제외, Python 링크 설치 |
| [`scripts/setup.sh`](scripts/setup.sh) | `vcs import --recursive src/external < dependencies.repos`, `apt install ros-humble-spinnaker-camera-driver`, `rosdep install --from-paths src ...` | 도메인을 `~/.bashrc` 에 추가, 옛 카메라 드라이버 치우기 |
| [`scripts/check_car.sh`](scripts/check_car.sh) | `ls /opt/ros`, `ping 192.168.0.11`, `lsusb`, `ls /dev/sensors/vesc`, `df -h` 등 | 9가지 점검(차선 모델 실행 환경 포함)을 한 번에, 읽기만 한다 |
| [`scripts/stop_stack.sh`](scripts/stop_stack.sh) | `pkill -INT -f "ros2 launch bringup"`, 남은 노드 끄기, `ros2 daemon stop && ros2 daemon start` | 고아 노드까지 찾아 끄기 |
| [`scripts/record_bag.sh`](scripts/record_bag.sh) | `ros2 bag record --storage sqlite3 --qos-profile-overrides-path scripts/recording_qos.yaml -o bags/<이름> <프리셋 토픽 20여 개>` | 프리셋별 토픽 목록, 도메인, 설정·커밋 기록 남기기 |
| [`scripts/live_watch.py`](scripts/live_watch.py) | `ros2 topic echo /autonomy`, `/mode`, `/scan_filtered`, `/odom`, `/drive`, `/sensors/core` … 를 한꺼번에 | 장애물 거리·평균속도·실제 조향 계산, 0.5초 갱신 |

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup race.launch.py --show-args   # race 가 받는 인자 목록을 직접 확인
```

</details>

**조이스틱**: RB 한 번 = 자율 ON, 다시 한 번 = OFF. LB 를 누른 채 스틱 = 수동 (자율 OFF). 아무것도 안 누르면 정지.

**ROS 도메인**: 2조는 `ROS_DOMAIN_ID=2` 를 쓴다. launch 와 `record_bag.sh` 는 이 값을 직접 지정하고, `ros2 topic`, rviz, 시뮬레이터는 터미널 값을 따른다. 매번 치기 번거로우면 `echo 'export ROS_DOMAIN_ID=2' >> ~/.bashrc` (zsh는 `~/.zshrc`).

<details>
<summary>launch 인자 전체</summary>

| 인자 | 값 | 뜻 |
| --- | --- | --- |
| `profile` | `fast`, `safe`, `super_fast`, `sim` | 파라미터 프로필. 기본 `fast`. `safe.yaml` 위에 덮어쓴다 (`sim` 은 `stack` 만, `super_fast` 는 시연에 쓰지 않음) |
| `planner` | `dwa`, `wall_gap` | LiDAR 계획기. 기본 `dwa` |
| `course` | `none`, `cw`, `ccw` | 트랙 도는 방향. 차선은 바깥 선을 따르고, `planner:=dwa` 면 코스 기억도 켠다 |
| `force_mode` | `AUTO`, `WALL`, `GAP`, `LANE` | 모드 고정. 제어기 하나만 시험할 때 쓴다. AEB는 항상 동작한다 |
| `use_model` | `true`, `false` | waypoint 모델 사용. 기본 false = 고전 검출만 |
| `model_dir` | 폴더 | `model.onnx`, `meta.json` 위치. 기본 `models/current` |
| `motor` | `3300`, `4100` | 모터별 게인. 기본 3300 kV (`race`, `drivers`) |
| `use_camera` | `true`, `false` | 카메라 드라이버 사용 여부 (`race`, `drivers`) |
| `camera_serial` | 숫자 | 카메라 시리얼. 이 차는 `25320907` (`race`, `drivers`) |
| `rb_toggle` | `true`, `false` | true: RB 한 번에 ON/OFF (기본). false: RB 누르는 동안만 자율 |

</details>

## 구조

```text
/scan → scan_filter → /scan_filtered ─┬→ wall_planner → /path_wall → wall_follow → /drive_wall ┐
                                      ├→ gap_planner  → /path_gap  → gap_follow  → /drive_gap  ┤
                                      └→ dwa_planner  → /path_dwa  ↗ (planner:=dwa 일 때 위 두 계획 대신)
/flir_camera/image_raw → lane_detector → /lane_state → lane_follow → /drive_lane ─────────────┼→ mode_manager → /drive → ackermann_mux → VESC
                              └ /lane_bev → lane_model → /lane_waypoints_model ↗               │   (모드 선택, AEB, RECOVER)
/joy → joy_toggle → /teleop, /autonomy ──────────────────────────────────────── ackermann_mux ┘
```

| 폴더 | 하는 일 |
| --- | --- |
| [`src/bringup`](src/bringup/README.md) | launch 파일과 파라미터 (`config/`). 숫자는 전부 여기 |
| [`src/msgs`](src/msgs/README.md) | `LaneState`, `LocalPath` 메시지 |
| [`src/perception`](src/perception/README.md) | 스캔 정규화, 카메라 → BEV, 차선 검출, waypoint 모델 추론 |
| [`src/local_planner`](src/local_planner/README.md) | LiDAR 계획. 스캔 → 목표점 (wall, gap, DWA + 코스 기억) |
| [`src/control`](src/control/README.md) | 추종. 목표점·waypoint → 조향각과 속도 (wall, gap, lane) |
| [`src/mode_manager`](src/mode_manager/README.md) | 모드 선택, AEB, RECOVER, 조이스틱 토글. 차로 나가는 명령은 여기서만 나온다 |
| `scripts/` | 빌드, 녹화(`record_bag.sh`), 상태 화면(`live_watch.py`), bag 분석 |
| `tools/` | ROS 패키지가 아닌 도구. 아래 표 |
| [`training`](training/README.md) | waypoint 모델 학습 (ROS 패키지 아님) |
| [`data/samples`](data/samples/README.md) | 테스트용 스캔·이미지 샘플 |
| [`docs`](docs/README.md) | 약속(토픽·부호), 하드웨어, 체크리스트, 계획, 설정 안내, 시연 결과, 지난 주차 할 일과 기록(`archive/`). 문서 지도는 docs/README.md |
| [`resources`](resources/README.md) | 발표 자료, 차량 사진, 3D 출력 부품 (STL) |
| `src/external` | 외부 드라이버. `dependencies.repos` 로 받고 수정하지 않는다 (커밋 안 함) |

<details>
<summary>tools/ 와 scripts/ 목록</summary>

| 도구 | 하는 일 |
| --- | --- |
| [`tools/lane_viewer`](tools/lane_viewer/README.md) | 카메라·BEV·waypoint 실시간 확인 화면 (브라우저) |
| [`tools/bag_viz`](tools/bag_viz/README.md) | bag → 주행 로그 뷰어 파일 |
| [`tools/cam_sim`](tools/cam_sim/README.md) | 노출·HSV·카메라 각도를 바꿔 보는 시뮬레이터 (브라우저) |
| [`tools/odom_check`](tools/odom_check/README.md) | odom 거리·회전·스톨 점검 |
| [`tools/slam_test`](tools/slam_test/README.md) | bag 으로 slam_toolbox 지도·측위 시험 |
| [`tools/speed_profile`](tools/speed_profile/README.md) | 코스 위치별 속도 상한 설계 (최종 버전에 쓰지 않음) |
| [`tools/motor_sim`](tools/motor_sim/README.md) | 모터·기어비별 v_max, a_max, 랩타임 비교표 |
| `tools/sim_check`, `tools/sim_watch` | 시뮬레이터 하네스, 랩·멈춤 판정 (`scripts/sim_watch.py`) |

| 스크립트 | 하는 일 |
| --- | --- |
| [`setup.sh`](scripts/setup.sh), [`build.sh`](scripts/build.sh), [`check_car.sh`](scripts/check_car.sh) | 처음 설치, 빌드, 설치·하드웨어 점검 |
| [`stop_stack.sh`](scripts/stop_stack.sh) | 남은 노드까지 모두 끄기 |
| [`record_bag.sh`](scripts/record_bag.sh) | 프리셋별 rosbag 녹화 |
| [`live_watch.py`](scripts/live_watch.py) | 주행 상태 터미널 화면 |
| [`latency_report.py`](scripts/latency_report.py), [`scan_report.py`](scripts/scan_report.py), [`speed_report.py`](scripts/speed_report.py), [`circle_report.py`](scripts/circle_report.py), [`odom_sign_check.py`](scripts/odom_sign_check.py) | bag·실시간 분석 |
| [`extract_samples.py`](scripts/extract_samples.py), [`extract_fsm_trace.py`](scripts/extract_fsm_trace.py) | bag → `data/samples/` |
| [`sim_watch.py`](scripts/sim_watch.py) | 시뮬레이터 랩 타임·멈춤 감시 |

</details>

## 코드 규칙

알고리즘은 `core/` 폴더의 순수 함수로 작성하고(rclpy 금지), ROS 노드는 메시지를 옮기기만 한다. 숫자는 코드에 쓰지 않고 `config/*.yaml` 에 둔다. 토픽과 부호는 [docs/interfaces.md](docs/interfaces.md) 를 따른다. 전체 규칙은 [AGENTS.md](AGENTS.md) (Claude Code 와 Codex 가 같이 읽는다).

<details>
<summary>팀원 담당 함수와 테스트 (11월 구현 과제)</summary>

Ubuntu나 ROS가 없어도 된다. Python만 있으면 시작할 수 있다.

```bash
git clone https://github.com/leemyungsub324/2026AUTOLAB_team2.git   # 레포를 받는다
cd 2026AUTOLAB_team2
pip install -r requirements-dev.txt                                  # numpy, OpenCV, pytest 설치
python3 -m pytest                                                    # 전체 테스트 실행
```

`tools/motor_sim/limits.py` 의 `v_max`, `a_max` 는 stub 으로 남았다. 나머지는 모두 구현됐다.

| 담당 | 파일 | 함수 | 테스트 |
| --- | --- | --- | --- |
| 라이다 | `src/local_planner/local_planner/core/gap.py` | `preprocess`, `safety_bubble`, `disparity_extend`, `find_max_gap`, `best_point` | `test_gap.py` |
| 라이다 | `src/local_planner/local_planner/core/wall.py` | `wall_distance`, `center_error` | `test_wall.py` |
| 라이다 | `src/control/control/core/tracking.py` | `PID` | `test_tracking.py` |
| 라이다 | `src/perception/perception/core/scan_utils.py` | `cluster_scan`, `find_obstacles` | `test_scan_utils.py` |
| 카메라 | `src/perception/perception/core/lane.py` | `lane_mask`, `lane_waypoints` | `test_lane.py` |
| 카메라 | `src/control/control/core/lane_ctrl.py` | `pure_pursuit` | `test_lane_ctrl.py` |
| 하드웨어·컨트롤 | `tools/motor_sim/limits.py` | `v_max`, `a_max` (**stub**) | `python3 -m pytest tools/motor_sim` |
| 하드웨어·컨트롤 | `src/control/control/core/tracking.py` | `speed_from_front`, `speed_from_steer` | `test_tracking.py` |

하드웨어·컨트롤 담당은 [mount.yaml](src/bringup/config/mount.yaml), `vesc.yaml`, `motor_3300.yaml` 의 실측값과 `safe.yaml`, `fast.yaml` 의 속도·가속 한계도 맡는다. 치수의 출처는 [하드웨어 문서](docs/hardware.md).

테스트 결과 읽는 법

- `xfailed`: 아직 구현 안 함.
- `xpassed`: 구현했고 통과.
- `failed`: 구현했는데 기대와 다르다. 메시지를 읽고 고친다. 목표는 failed 0개다.

코드를 올리는 법: 내 브랜치를 만들고, VS Code의 소스 제어 탭에서 커밋한 뒤, GitHub에서 PR을 연다. 한 명이 승인하면 병합한다. Claude Code를 쓴다면 `/check` 로 테스트 결과를 쉬운 말로 설명받을 수 있다.

읽을거리: [Lab 3 Wall Following](https://github.com/f1tenth/f1tenth_lab3_template/tree/2c559dad05ac06d2352794e4e37ec243d95e4b5f), [Lab 4 Follow the Gap](https://github.com/f1tenth/f1tenth_lab4_template/tree/68bda6b1346b741e3d10da68736ae47dbe7c6743)

</details>

## 데이터

rosbag 원본은 커밋하지 않는다. 녹화는 `./scripts/record_bag.sh <camera|lidar|motor|all|noimage> <이름>` 으로 `bags/` 에 하고, 팀 공유 드라이브에 올린다. 모델(`models/`)도 커밋하지 않고 공유 드라이브로 주고받는다. 테스트용 샘플은 [data/samples](data/samples/README.md).

## 자료

발표 자료, 차량 사진, 3D 모델 같은 코드 밖의 결과물은 [resources/](resources/README.md) 에 있다. 3D 출력 부품과 조립 방법은 [resources/cad/](resources/cad/README.md). 최종 발표: [2026_자동차공학실험-데굴데굴.pptx](resources/presentation/2026_자동차공학실험-데굴데굴.pptx), [2026_자동차공학실험-데굴데굴.pdf](resources/presentation/2026_자동차공학실험-데굴데굴.pdf).

## 라이선스

[MIT License](LICENSE). Copyright (c) 2026 2026AUTOLAB Team 2 (데굴데굴). 팀원은 위 [팀](#팀) 표.

`src/external` 의 외부 드라이버와 `training/week13/label_geometry/` 는 각자의 원래 라이선스를 따른다.
