# 풀스택 구동 방법

차량의 Jetson에서 센서 드라이버와 우리 노드를 한 번에 띄워 달리는 방법이다. 명령은 전부 레포 루트에서 실행한다.

> 12/17 최종 시연을 이 절차로 마쳤다 (3바퀴 44초, 43초, 전체 1등. [결과와 확정된 값](docs/final_2026-12-17.md)). 처음 하는 사람은 [1. 최신 코드 받아 빌드하기](#1-최신-코드-받아-빌드하기) → [2. 달리기](#2-달리기) 순서로 본다. 막히면 [문제 해결](#문제-해결).

## 한눈에 보기

```bash
cd ~/2026AUTOLAB_team2
export ROS_DOMAIN_ID=2
source install/setup.bash      # zsh는 setup.zsh
ros2 launch bringup race.launch.py profile:=fast planner:=dwa camera_serial:=25320907
```

조이스틱 **RB를 한 번 누르면** 자율주행을 시작하고, **다시 한 번 누르면** 멈춘다. LB를 누르면 수동으로 넘어가면서 자율이 꺼진다.

자주 붙이는 인자 (전체 표는 [4. 구성 고르기](#4-구성-고르기)):

```bash
export ROS_DOMAIN_ID=2
# 최종 구성: DWA 계획기 + 트랙 방향(반시계) + 차선 모델. 시계 방향이면 course:=cw
ros2 launch bringup race.launch.py profile:=fast planner:=dwa course:=ccw \
  use_model:=true model_dir:=models/unet_v1 camera_serial:=25320907
```

- `planner:=dwa` 는 wall/gap 계획 대신 DWA 하나로 덕트 구간을 계획한다. `course:=cw|ccw` 는 트랙 도는 방향을 알려 준다. 차선은 바깥 선을 따르고, `planner:=dwa` 면 코스 기억을 켠다 (`ccw` 는 덕트 출구 판정에만 쓴다).
- 모델은 `models/unet_v1`, `models/resnet18_v3` 가 있다 ([training/week13/RESULTS_1201.md](training/week13/RESULTS_1201.md)).

| [`race.launch.py`](src/bringup/launch/race.launch.py) 가 띄우는 것 | 노드 |
| --- | --- |
| 드라이버 ([`drivers.launch.py`](src/bringup/launch/drivers.launch.py)) | TEA, 카메라, VESC 3개, ackermann_mux, joy, joy_toggle (`rb_toggle:=false` 면 joy_teleop), static TF 2개 |
| 우리 노드 ([`stack.launch.py`](src/bringup/launch/stack.launch.py)) | scan_filter, lane_detector, (`use_model:=true` 면) lane_model, lane_follow, mode_manager, 그리고 계획기에 따라 아래 |
| `planner:=dwa` (기본) | dwa_planner, wall_follow, gap_follow (둘 다 `/path_dwa` 를 따른다) |
| `planner:=wall_gap` | wall_planner, gap_planner, wall_follow, gap_follow |

<details>
<summary>단축 명령 <code>race</code> 와 <code>f110</code> (Jetson <code>~/.bashrc</code>)</summary>

이 차의 Jetson `~/.bashrc` 에는 단축 명령 두 개가 있다 (12/1 기준).

| 명령 | 실제로 하는 일 | 쓰는 때 |
| --- | --- | --- |
| `race` | `cd $HOME/2026AUTOLAB_team2 && source install/setup.bash && export ROS_DOMAIN_ID=2 && ros2 launch bringup race.launch.py camera_serial:=25320907` (기본 fast + dwa) | 우리 풀스택. 수동(LB)과 자율(RB) 모두 |
| `f110` | `cd $HOME/f1tenth_ws && source install/setup.bash && ros2 launch f1tenth_stack bringup_launch.py` | f1tenth 기본 스택. 수동 주행만 |

- **`race` 와 `f110` 을 동시에 켜지 않는다.** 둘 다 joy, joy_teleop, VESC 3개, ackermann_mux 를 같은 이름으로 띄운다. VESC 시리얼 포트를 둘이 잡으려 하고, mux 가 두 개라 한쪽이 정지를 내는 동안 다른 쪽이 주행 명령을 낼 수 있다.
- `f110` 은 우리 보정값(`motor_3300.yaml`, `vesc.yaml`), TEA 라이다, 카메라를 쓰지 않는다. 수동 주행도 `race` 를 띄우고 LB 로 하면 된다.
- 켜기 전에 다른 쪽이 꺼졌는지 확인한다. 아무것도 안 나와야 한다.

```bash
export ROS_DOMAIN_ID=2 && ros2 node list | grep -E "vesc_driver|joy"
```

- `race` 는 위 표의 명령 네 개(`cd` → `source` → `export ROS_DOMAIN_ID=2` → `ros2 launch`)를 한 단어로 줄인 alias 다. 실제로 뜨는 것은 [`race.launch.py`](src/bringup/launch/race.launch.py) = [`drivers.launch.py`](src/bringup/launch/drivers.launch.py) + [`stack.launch.py`](src/bringup/launch/stack.launch.py).
- `race` 뒤에 인자를 붙이면 그대로 launch 로 간다. 예: `race planner:=dwa course:=cw`, `race force_mode:=GAP`.
- 다른 Jetson 에 `race` 를 만들려면 아래를 한 번 실행하고 새 터미널을 연다.

```bash
echo "alias race='cd \$HOME/2026AUTOLAB_team2 && source install/setup.bash && export ROS_DOMAIN_ID=2 && ros2 launch bringup race.launch.py camera_serial:=25320907'" >> ~/.bashrc
```

- 12/8 전에 만든 `race` 는 `profile:=safe` 가 박혀 있어 기본값(fast + dwa)이 안 먹는다. 아래로 그 인자를 지우고 새 터미널을 연다.

```bash
sed -i "s/race.launch.py profile:=safe /race.launch.py /" ~/.bashrc
```

</details>

## ROS 도메인

2조는 `ROS_DOMAIN_ID=2` 를 쓴다. 같은 네트워크의 다른 팀과 도메인이 같으면 토픽이 섞여서, **다른 팀의 `/drive` 명령이 우리 차로 들어올 수 있다.**

- `race`, `drivers`, `stack` launch와 `scripts/record_bag.sh` 는 터미널 설정과 상관없이 도메인 2로 뜬다.
- `ros2 topic`, `ros2 run`, rviz, 시뮬레이터는 터미널 값을 따른다. 그래서 터미널마다 `export ROS_DOMAIN_ID=2` 가 필요하다. 다른 노트북에서 볼 때도 마찬가지다.
- `scripts/setup.sh` 가 `~/.bashrc`, `~/.zshrc` 에 넣어 준다. `setup.sh` 를 쓰지 않는 PC는 직접 넣는다.

```bash
echo 'export ROS_DOMAIN_ID=2' >> ~/.bashrc   # zsh는 ~/.zshrc
```

## 1. 최신 코드 받아 빌드하기

Jetson 에는 레포가 `~/2026AUTOLAB_team2` 에 이미 있다. 달리기 전에 GitHub 의 최신 코드를 받아 빌드한다. 첫 줄의 `BRANCH` 에 받을 브랜치 이름을 넣는다 (`main`, `MS_1203` 등).

```bash
BRANCH=main
cd ~/2026AUTOLAB_team2
git status -s
git add -A
git stash push -m "jetson $(date +%m%d-%H%M)"    # 로컬 변경은 지우지 않고 보관
git fetch origin
git switch ${BRANCH:?먼저 BRANCH 를 정하세요}
git pull --ff-only origin $BRANCH
./scripts/build.sh
source install/setup.bash && export ROS_DOMAIN_ID=2
```

- **로컬 변경을 지우지 않는다.** `git reset --hard`, `git clean -fd` 는 커밋하지 않은 수정을 되돌릴 수 없게 지운다 (12/1 에 실제로 잃었다).
- `config/*.yaml` 이나 `launch/*.py` 만 바뀌었어도 다시 빌드한다. `install/` 에 복사본으로 들어가서, 빌드하지 않으면 launch 가 옛 값을 읽는다. `bringup` 만 바뀌었으면 `./scripts/build.sh --packages-select bringup`.

<details>
<summary><a href="scripts/build.sh"><code>./scripts/build.sh</code></a> 가 대신 하는 명령</summary>

```bash
source /opt/ros/humble/setup.bash          # ROS 2 Humble 환경
colcon build --base-paths src --symlink-install --packages-skip f1tenth_stack "$@"
```

- `--base-paths src`: 레포 루트가 워크스페이스, 패키지는 `src/` 아래만 찾는다.
- `--symlink-install`: Python 파일을 복사하지 않고 링크한다. 노드 코드를 고치면 다시 빌드하지 않아도 된다. 단 `config/`, `launch/` 는 복사본이라 다시 빌드해야 한다.
- `--packages-skip f1tenth_stack`: f1tenth 기본 launch 묶음(Hokuyo/SICK 용)은 우리 `bringup` 으로 대체해서 빌드하지 않는다. 그 아래 vesc, ackermann_mux, teleop_tools 는 빌드한다.
- `"$@"`: 뒤에 붙인 인자(`--packages-up-to bringup`, `--packages-select bringup`)를 colcon 에 그대로 넘긴다.

</details>

<details>
<summary>stash 다루기, fast-forward 실패, 원격과 같은지 확인</summary>

- 보관한 것 보기: `git stash list`. 내용 보기: `git stash show -p stash@{0}`. 다시 꺼내기: `git stash pop`. 필요 없으면 `git stash drop stash@{0}`.
- `pull --ff-only` 가 `Not possible to fast-forward` 로 멈추면 Jetson 에 그 브랜치의 로컬 커밋이 있다는 뜻이다. 지우지 말고 먼저 백업 브랜치로 올린다: `git branch jetson-backup && git push -u origin jetson-backup`.
- 끝나면 원격과 같은지 확인한다. 첫 줄에 `[ahead]`, `[behind]` 가 없고 두 해시가 같으면 된다.

```bash
git fetch origin && git status -sb && git rev-parse HEAD origin/$BRANCH
```

</details>

<details>
<summary>새 Jetson 에 처음 설치할 때</summary>

레포를 받고 `./scripts/setup.sh`(드라이버와 의존성 설치, 도메인 설정, sudo 비밀번호를 물을 수 있다)를 먼저 실행한다. 카메라 드라이버는 apt 버전을 쓰므로 빌드하지 않는다.

```bash
git clone https://github.com/leemyungsub324/2026AUTOLAB_team2.git ~/2026AUTOLAB_team2 && cd ~/2026AUTOLAB_team2 && ./scripts/setup.sh
./scripts/check_car.sh          # 설치와 하드웨어 연결 점검 (읽기만 한다)
```

- 다른 PC의 폴더를 통째로 복사하지 않는다. `build/`, `install/` 은 그 PC 전용이라 Jetson에서 꼬인다.
- 노트북에서 젯슨에 접속해 작업하려면(VS Code Remote-SSH, 비밀번호 없이 git push) [docs/setup/vscode_ubuntu.md](docs/setup/vscode_ubuntu.md) 또는 [docs/setup/vscode_wsl.md](docs/setup/vscode_wsl.md).
- 하드웨어 연결과 보정은 [차량 구동 체크리스트](docs/car_bringup.md)를 순서대로 따른다. 고정 IP, VESC udev 규칙, LiDAR 방향, 모터 게인, 트랙 실측값이 여기 들어간다. **이 값을 맞추기 전에는 자율주행하지 않는다.**
- 조이스틱을 쓰는 계정은 `input` 그룹에 있어야 한다. ssh 로만 접속하면 권한이 없어 `/joy` 가 나오지 않는다. 한 번만 하면 된다.

```bash
sudo usermod -aG input $USER   # 조이스틱 장치(/dev/input/event*) 읽기 권한. 다시 접속해야 적용된다
```

</details>

<details>
<summary><a href="scripts/setup.sh"><code>./scripts/setup.sh</code></a> 와 <a href="scripts/check_car.sh"><code>./scripts/check_car.sh</code></a> 가 대신 하는 명령</summary>

`setup.sh` (처음 한 번, 또는 `dependencies.repos` 가 바뀌었을 때):

```bash
echo 'export ROS_DOMAIN_ID=2' >> ~/.bashrc                 # ~/.zshrc 도. 이미 다른 값이 있으면 바꾸지 않고 알려 준다
vcs import --recursive src/external < dependencies.repos    # 외부 드라이버 (vesc, ackermann_mux, teleop_tools, ydlidar)
# 예전 소스 빌드 카메라 드라이버(src/external/flir_camera_driver, install/·build/ 의 flir·spinnaker)를 ~/team2_backup_flir 로 옮긴다
sudo apt-get install -y ros-humble-spinnaker-camera-driver  # 카메라 드라이버는 apt 버전 (Jetson 에서만)
sudo rosdep init                                            # 이 PC 에서 처음 한 번
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src -y -r --rosdistro humble \
  --skip-keys "urg_node sick_scan_xd rosbridge_server"      # 쓰지 않는 f1tenth_stack 전용 의존성은 뺀다
```

`check_car.sh` 는 아무것도 바꾸지 않고 아래를 차례로 본다. 결과는 `[ OK ]`, `[WARN]`, `[FAIL]`.

| 절 | 보는 것 | 직접 확인하는 명령 |
| --- | --- | --- |
| 1. OS와 ROS | Ubuntu 22.04, `/opt/ros/humble`, `vcs` | `lsb_release -r`, `ls /opt/ros` |
| 2. ROS 도메인 | `~/.bashrc`, `~/.zshrc` 의 `ROS_DOMAIN_ID=2` | `grep ROS_DOMAIN_ID ~/.bashrc` |
| 3. 다른 워크스페이스 | f1tenth_ws 등을 자동 source 하는지 | `grep source ~/.bashrc` |
| 4. 빌드 상태 | `src/external`, `install/`, 카메라 드라이버가 apt 버전인지 | `ros2 pkg prefix spinnaker_camera_driver` |
| 5. LiDAR | 192.168.0.x 고정 IP, TEA(192.168.0.11) ping | `ip -4 addr`, `ping 192.168.0.11` |
| 6. 카메라 | USB 인식, usbfs 메모리 1000 MB 이상, USB3 포트 | `lsusb`, `lsusb -t` |
| 7. VESC·조이스틱 | `/dev/sensors/vesc`, `/dev/input/js0`, dialout 그룹 | `ls -l /dev/sensors/vesc /dev/input/js0` |
| 8. 저장 공간 | 20 GB 이상 | `df -h .` |

</details>

## 2. 달리기

1. 배터리를 연결하고 조이스틱을 켠다. 새 설정의 첫 구동은 **바퀴를 띄운 상태**로 한다.
2. 지난번 노드가 남아 있으면 `./scripts/stop_stack.sh` 로 끈다. 그다음 [한눈에 보기](#한눈에-보기) 명령으로 띄운다.
3. 다른 터미널에서 [상태를 확인](#3-상태-확인)한다. RB를 누르기 전에는 `/mode` 가 `WALL` 이어도 차는 서 있는 것이 정상이다.
4. 차를 트랙에 놓는다. 출발 위치가 차선 구간이면 `safe.yaml` 의 `initial_mode` 를 `LANE` 으로 바꾼 뒤 다시 띄운다.
5. 차 옆에 사람을 두고 RB를 한 번 누른다. 위험하면 RB를 다시 누르거나 LB를 누른다.
6. 끝나면 RB를 눌러 자율을 끄고 launch 터미널에서 `Ctrl-C` 를 누른다.

<details>
<summary><a href="scripts/stop_stack.sh"><code>./scripts/stop_stack.sh</code></a> 가 대신 하는 일</summary>

터미널을 그냥 닫으면 노드가 고아로 남아 다음 실행과 같은 토픽에 옛 명령을 낸다 (12/2 시뮬: 옛 gap_follow 가 `/drive_gap` 에 계속 냄). 손으로 하면 이렇다.

```bash
export ROS_DOMAIN_ID=2
ros2 node list                                     # 남은 노드 확인
pkill -INT -f "bin/ros2 launch bringup "           # launch 에 Ctrl-C 를 보낸다. launch 가 자식 노드를 정리한다
pkill -INT -f "$HOME/2026AUTOLAB_team2/install/"   # launch 없이 남은 우리 노드 (install/<패키지>/lib/ 실행 파일)
ros2 daemon stop && ros2 daemon start              # 데몬이 기억하는 옛 토픽 목록을 지운다
```

스크립트는 여기에 더해, launch 의 자식(rviz, map_server 처럼 이름으로 못 찾는 것)을 PID 로 미리 모아 두고, SIGINT 로 안 꺼진 것만 마지막에 SIGKILL 한다.
`--dry` 는 끌 목록만 보여 주고, `--sim` 은 f1sim_ms 시뮬레이터도 같이 끈다.

</details>

| 조이스틱 | 동작 (기본 `rb_toggle:=true`) |
| --- | --- |
| 시동 직후, 아무것도 안 누름 | 정지 |
| RB 한 번 | 자율주행 ON. 손을 떼도 계속 달린다 |
| RB 다시 한 번 | 자율주행 OFF, 정지 |
| LB 누른 채 스틱 | 수동 주행 (스틱 끝 5.2 m/s ≈ VESC 상한(13T), 12/9 까지는 2 m/s). 자율은 OFF 되고, LB를 떼면 정지 |

옛 방식(RB를 누르고 있는 동안만 자율)은 `rb_toggle:=false` 를 붙인다.

**주의**:
- 토글이라 손을 떼도 멈추지 않는다. 멈추는 방법은 RB 한 번, LB, launch 터미널 `Ctrl-C` 셋이다. 차 옆 사람은 셋 중 하나를 바로 할 수 있어야 한다.
- `/joy` 가 0.5초 끊기면 (`joy_node` 가 죽거나 수신기가 빠지면) joy_toggle 이 자율을 끄고 정지 명령을 계속 낸다.
- 하지만 F710 은 패드 배터리가 떨어지거나 절전에 들어가도 USB 수신기가 `/joy` 를 마지막 값으로 계속 낼 수 있다. 그러면 끊김을 알아채지 못하고 RB 도 듣지 않는다. 달리기 전에 패드 배터리를 확인하고, 반응이 없으면 `Ctrl-C` 한다.

## 3. 상태 확인

launch를 띄운 채로 다른 터미널에서 실행한다. 한 화면에 0.5초마다 모아 보는 것이 가장 편하다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash   # zsh는 setup.zsh
python3 scripts/live_watch.py      # 자율 ON/OFF, /mode, 장애물, 평균속도, 조향, 배터리, CPU·RAM, 토픽 Hz
```

차선 화면은 `python3 tools/lane_viewer/lane_viewer.py` 를 띄우고 브라우저에서 `http://localhost:8080` ([tools/lane_viewer](tools/lane_viewer/README.md)).

<details>
<summary><a href="scripts/live_watch.py"><code>live_watch.py</code></a> 가 보는 토픽과 같은 내용을 ros2 topic 으로 보기</summary>

`live_watch.py` 는 노드 하나가 아래 토픽을 모두 구독하고 0.5초마다 화면을 다시 그린다. `ros2 topic echo` 를 `watch` 로 여러 개 돌리면 매번 프로세스를 새로 띄워서 1~2초씩 걸리므로 이렇게 했다.

| 화면 줄 | 토픽 | 계산 |
| --- | --- | --- |
| 자율주행 | `/autonomy` | true 가 된 뒤 지난 시간 |
| /mode | `/mode`, `/rosout` | 모드 유지 시간, mode_manager 의 마지막 경고 (`STOP: aeb` 등) |
| 장애물, 최근접, 유효 빔 | `/scan_filtered` | mode_manager 와 같은 `front_distance`, `valid_ratio` (폭 ±0.2 m 통로, 정면 60°) |
| 속도, 자율 구간 평균 | `/odom` | 최근 5초 평균, 자율 ON 뒤 거리 ÷ 시간 (odom 게인 4200, 줄자와 ±1 % 안) |
| 조향 | `/drive`, `/ackermann_cmd`, `/sensors/imu` | 명령, mux 출력, IMU 회전 속도로 역산한 실제 조향 |
| 배터리 | `/sensors/core` | 전압 ÷ 셀 수(3S), 모터·입력 전류 |
| CPU, RAM | `/proc/stat`, `/proc/meminfo` | 토픽이 아니라 Jetson 자체 |
| 차선, 경로 | `/lane_state`, `/path_dwa`·`/path_gap`·`/path_wall`, `/dwa_state` | valid, clearance, 목표점 |

같은 내용을 하나씩 보려면:

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash                 # zsh는 setup.zsh
ros2 topic echo /mode --field data        # LANE, WALL, GAP, STOP, RECOVER
ros2 topic echo /autonomy --field data    # true 면 자율 ON
ros2 topic hz /scan_filtered              # 약 20 Hz (tea.yaml 은 30 이지만 12/10 까지 실제 20 Hz)
ros2 topic hz /flir_camera/image_raw      # 약 40 Hz
ros2 topic echo /lane_state --once        # 차선 인식 결과 (고전 검출의 waypoint)
ros2 topic hz /lane_waypoints_model       # use_model:=true 일 때 모델 출력
ros2 topic echo /dwa_state                # planner:=dwa 일 때 고른 조향, 코스 기억 위치
ros2 topic echo /drive --field drive      # mode_manager 가 내는 명령
ros2 topic echo /sensors/core --field state.voltage_input   # 배터리 전압
ros2 topic echo /rosout | grep -A2 mode_manager             # STOP·RECOVER 이유
```

</details>

## 4. 구성 고르기

| 하고 싶은 것 | launch 명령 |
| --- | --- |
| 수동 주행, rosbag 수집 | `ros2 launch bringup drivers.launch.py camera_serial:=25320907` |
| 전체 (fast + DWA, 기본) | `ros2 launch bringup race.launch.py camera_serial:=25320907` |
| **전체 (fast + DWA + 코스 기억)** | **`ros2 launch bringup race.launch.py camera_serial:=25320907 course:=cw`** (반시계면 `ccw`) |
| 12/8 이전 기본 (safe + wall + gap) | `ros2 launch bringup race.launch.py camera_serial:=25320907 profile:=safe planner:=wall_gap` |

어느 구성이든 AEB는 동작한다. 제어기 하나만 시험하려면 `force_mode:=WALL|GAP|LANE` 을 붙인다 (아래 인자 표).

<details>
<summary>launch 인자 전체 (profile, planner, course, force_mode, 모델, 모터, 카메라, RB 토글의 값과 기본값)</summary>

| 인자 | 값 | 기본값 | 뜻 |
| --- | --- | --- | --- |
| `profile` | `fast`, `safe`, `super_fast` | `fast` | 파라미터 프로필. `safe.yaml` 위에 덮어쓴다. `super_fast` 는 시연에 쓰지 않았다 |
| `planner` | `dwa`, `wall_gap` | `dwa` | LiDAR 계획기. `dwa` 면 wall/gap 계획 대신 `dwa_planner` 하나가 `/path_dwa` 를 낸다 |
| `course` | `none`, `cw`, `ccw` | `none` | 트랙 도는 방향 (`config/course_cw.yaml`, `course_ccw.yaml`). 차선의 바깥 선 선택에 쓰고, 코스 기억은 `planner:=dwa` 일 때만 쓴다 |
| `force_mode` | `AUTO`, `WALL`, `GAP`, `LANE` | `AUTO` | 모드 고정 |
| `use_model` | `true`, `false` | `false` | waypoint 모델 사용. false 면 고전 검출만으로 달린다 |
| `model_dir` | 폴더 | `models/current` | `model.onnx`, `meta.json` 위치. 레포 루트 기준 |
| `motor` | `3300`, `4100` | `3300` | 모터별 게인 (kV) |
| `use_camera` | `true`, `false` | `true` | 카메라 드라이버 사용 여부 |
| `camera_serial` | 숫자 | `25320907` | 이 차의 카메라. 다른 카메라면 드라이버 오류 메시지에 실제 시리얼이 나온다 |
| `rb_toggle` | `true`, `false` | `true` | true: RB 한 번에 자율 ON/OFF. false: RB 누르는 동안만 자율 |

`course_*.yaml` 의 구간 길이는 시연 트랙의 주행 bag 에서 odom 과 자이로로 쟀다 (cw 12/7, ccw 12/11 에 재고 12/15 게인으로 보정. 파일 주석). 트랙이 다르면 다시 잰다.

</details>

## 5. 기록 남기기

launch를 띄운 채로 다른 터미널에서 실행하고, `Ctrl-C` 로 끝낸다. 도메인은 스크립트가 맞춰 준다.

```bash
./scripts/record_bag.sh noimage 1203_1600   # 주행 기본. 카메라 영상만 빼고 전부 + /rosout
./scripts/record_bag.sh all lap1            # 카메라 영상까지 전부 (용량 큼)
```

<details>
<summary>프리셋과 담기는 토픽</summary>

| 프리셋 | 담는 것 | 쓰는 때 |
| --- | --- | --- |
| `camera` | 카메라 + 공통 | 차선 모델 학습 |
| `lidar` | `/scan`, `/scan_filtered` + 공통 | wall/gap/dwa 튜닝, 샘플 추출 |
| `motor` | VESC(`/sensors/*`, `/commands/*`) + 공통 | ERPM 게인, 서보 오프셋 |
| `all` | 위 전부 + 우리 노드 출력 | 영상까지 필요할 때 |
| `noimage` | `all` 에서 `image_raw` 를 빼고 `/rosout` 추가 | 주행 기본 |

- 공통: `/odom /teleop /ackermann_cmd /joy /autonomy /tf_static`. 우리 노드 출력: `/drive*`, `/lane_state`, `/lane_waypoints_model`, `/mode`, `/path_*`, `/dwa_state`.
- 끝나면 bag 폴더에 그때의 `config/*.yaml` 과 `record_info.txt`(git 커밋 포함)를 남긴다.

</details>

<details>
<summary><a href="scripts/record_bag.sh"><code>./scripts/record_bag.sh noimage 1203_1600</code></a> 가 대신 하는 명령</summary>

```bash
export ROS_DOMAIN_ID=2                                   # launch 와 같은 도메인
ros2 topic list                                          # 지금 안 나오는 토픽을 미리 알려 준다 (녹화는 그대로 한다)
ros2 bag record --storage sqlite3 \
  --qos-profile-overrides-path scripts/recording_qos.yaml \
  -o bags/1203_1600 \
  /flir_camera/camera_info /scan /scan_filtered \
  /sensors/core /sensors/servo_position_command /sensors/imu /commands/motor/speed /commands/servo/position \
  /odom /teleop /ackermann_cmd /joy /autonomy /tf_static \
  /drive /drive_wall /drive_gap /drive_lane /lane_state /lane_waypoints_model /mode \
  /path_wall /path_gap /path_dwa /dwa_state /rosout
# Ctrl-C 로 녹화가 끝나면
cp src/bringup/config/*.yaml bags/1203_1600/config/      # 그때의 파라미터
git rev-parse --short HEAD                               # → bags/1203_1600/record_info.txt (프리셋, 시각, 커밋, 커밋 안 한 변경 여부)
ros2 bag info bags/1203_1600                             # 길이와 토픽별 메시지 수 요약
```

- [`recording_qos.yaml`](scripts/recording_qos.yaml): `/tf_static` 은 시작할 때 한 번만 나오므로 transient_local 로 받는다. 그래야 녹화를 나중에 시작해도 센서 위치가 담긴다.
- 같은 이름의 bag 이 이미 있으면 덮어쓰지 않고 멈춘다. 이름을 빼면 `<프리셋>_<날짜_시각>`.
- Ctrl-C 는 녹화만 끝내고, 그 뒤의 기록 남기기는 계속한다 (`trap`).

</details>

<details>
<summary>bag 분석 도구</summary>

```bash
export ROS_DOMAIN_ID=2
python3 scripts/extract_samples.py bags/lap1          # 테스트용 샘플을 data/samples/ 로 추출
python3 scripts/scan_report.py bags/lap1              # LiDAR 주파수, 유효 각도 범위, 구간별 유효 비율
python3 scripts/latency_report.py bags/lap1           # 스캔이 찍힌 뒤 /ackermann_cmd 까지의 지연 (ms)
python3 scripts/latency_report.py --live              # 위와 같은 것을 실시간으로. 차(Jetson)에서 돌린다
python3 scripts/speed_report.py bags/lap1             # 속도 명령과 실제 odom 비교, 스톨 구간
python3 tools/odom_check/report.py yaw bags/lap1      # odom 회전과 IMU 자이로 비교
bash -c 'source install/setup.bash && python3 tools/bag_viz/export_bag.py bags/lap1'   # bag 뷰어용 파일
ros2 bag info bags/lap1                               # 길이, 토픽별 메시지 수
```

스크립트: [extract_samples.py](scripts/extract_samples.py), [scan_report.py](scripts/scan_report.py), [latency_report.py](scripts/latency_report.py), [speed_report.py](scripts/speed_report.py), [odom_check/report.py](tools/odom_check/report.py), [bag_viz/export_bag.py](tools/bag_viz/export_bag.py). 무엇을 보는지는 각 파일 맨 위 docstring 에 있다.

bag 을 안 뜬 주행은 launch 로그(`~/.ros/log/<시각>/launch.log`)에 `STOP:` 기록이 남는다.

</details>

## 6. 차 없이 시험하기 (개발 PC)

시뮬레이터 [f1sim_ms](https://github.com/leemyungsub324/f1sim_ms) 로 우리 노드를 그대로 띄워 볼 수 있다. LiDAR만 있어서 벽 추종, gap, DWA, AEB를 볼 수 있고 카메라 구간은 볼 수 없다.

| | A. gym만 (ROS 없음) | B. 시뮬레이터 + 우리 launch |
| --- | --- | --- |
| 시험하는 것 | core 함수 (`plan_gap`/`plan_walls` + `track`). `safe.yaml` 값을 그대로 읽는다 | 노드, 토픽, 모드 전환, AEB까지 전체 |
| 절차 | [docs/archive/week12_LIDAR.md](docs/archive/week12_LIDAR.md) 4절 | **[SIM_STACK.md](SIM_STACK.md)** |
| 상태 | 11/19 맵·루프 동작 확인 | 12/2 `autolab_track` 에서 AUTO 3바퀴 연속 완주 |

## 문제 해결

launch 터미널의 `STOP:` 로그가 차가 멈춘 이유다. `RECOVER:` 는 AEB 로 선 뒤 짧게 후진하는 중이다.

<details>
<summary>STOP 이유와 주행 중 증상</summary>

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `STOP: no scan` | LiDAR 스캔이 안 온다 | 이더넷 고정 IP 확인, `ros2 topic hz /scan` |
| launch 직후 5초쯤 `STOP: no scan` | TEA 가 켜지는 중이다 (init 약 3초 + 시작 약 2.6초) | 정상이다. `Lidar has started!` 가 나올 때까지 기다린다. 이 사이에 `Ctrl-C` 하면 드라이버가 꼬여 죽는다 |
| `STOP: lidar blind` | 전체 시야(±150°)에 유효한 빔이 거의 없다. 정면만 빈 곳(덕트 출구)은 서지 않고 `front_empty_speed` 로 감속한다 | LiDAR 전원과 가림 확인. 검은 덕트 구간에서는 빔이 많이 빠진다 (`live_watch` 의 유효 빔 %) |
| `STOP: aeb` | 앞이 막혀서 멈췄다 | 앞을 치우면 풀린다. 막힌 것이 없으면 `ttc_engage_s` 와 `/odom` 속도 확인 |
| `STOP: no command from WALL` | 그 제어기 노드가 죽었거나, 차선을 오래 잃었다 | 로그 위쪽의 오류를 본다. `LANE` 이면 `/lane_state` 확인 |
| `/mode` 는 정상인데 차가 안 움직인다 | RB를 안 눌렀거나 VESC 문제 | `ros2 topic echo /autonomy`, `ros2 topic hz /ackermann_cmd`, VESC 전원과 `/dev/sensors/vesc` 확인 |
| 차선은 보이는데 엉뚱한 쪽으로 꺾는다 | 카메라 위치 값이 실제와 다르다 | `lane_viewer` 나 rviz 에서 `/lane_bev` 를 본다. 두 테이프가 평행하고 간격이 실측과 같아야 한다. 아니면 `safe.yaml` 의 `cam_pitch_deg`, `cam_height_m` |
| 출발이 굼뜨거나 저속에서 모터가 떤다 | 가속 제한이 작거나 최저 속도가 낮다 | `safe.yaml` 의 `max_accel`, `min_speed` |
| 차가 반대로 꺾거나 왼쪽 벽을 오른쪽으로 인식한다 | 보정이 안 됐다 | [체크리스트](docs/car_bringup.md) 2절과 4절 |
| `lane_model` 이 시작하자마자 죽는다 | 모델 폴더가 없거나 onnxruntime 이 없다 | `model_dir` 에 `model.onnx`, `meta.json` 확인. 차는 고전 검출로 계속 달린다 |

</details>

<details>
<summary>토픽·노드·도메인 문제</summary>

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `ros2 topic list` 에 토픽이 안 보인다 | 터미널의 도메인이 다르다 | `echo $ROS_DOMAIN_ID` 가 `2` 인지 보고, 아니면 `export ROS_DOMAIN_ID=2` |
| 시뮬레이터와 연결이 안 되고 `STOP: no scan` | 시뮬레이터 터미널의 도메인이 다르다 | 시뮬레이터를 `export ROS_DOMAIN_ID=2` 후 다시 띄운다 |
| 우리가 띄우지 않은 노드가 보인다 | 다른 팀이 도메인 2를 쓴다 | `ros2 node list` 로 확인하고 그 팀과 번호를 조정한다 |
| 노드가 두 개씩 보이거나 같은 토픽에 옛 명령이 섞인다 | 지난 launch 의 노드가 남았거나 `f110` 과 `race` 를 같이 켰다 | `./scripts/stop_stack.sh` 로 모두 끄고 다시 띄운다 |
| `/joy` 가 `ros2 topic list` 에는 있는데 `echo` 하면 아무것도 안 나온다 | 계정이 `input` 그룹에 없어 `joy_node` 가 조이스틱을 못 열었다. launch 로그에 `Opened joystick` 이 없다 | `sudo usermod -aG input $USER` 후 ssh 를 다시 접속. `id \| grep input` 으로 확인 |
| 조이스틱 조향이 왼쪽 끝에 고정된다 | F710 이 D 모드다. `joy_teleop.yaml` 은 X 모드 기준(조향 = 축 3) | 조이스틱 뒷면 스위치를 X 로 |
| 종료할 때 `joy_teleop` 이 `rcl_shutdown already called` 를 낸다 | joy_teleop 드라이버의 버그 | 무시한다 |

</details>

<details>
<summary>드라이버·빌드 문제</summary>

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| 카메라 드라이버가 시작 2초 만에 `exit code -11` 로 죽는다 | 소스로 빌드한 드라이버가 남아 apt 드라이버의 libSpinnaker 4.2 와 섞였다 | `./scripts/setup.sh` 를 다시 실행한다. apt 드라이버를 깔고 소스 빌드본을 `~/team2_backup_flir` 로 옮긴다 (`dependencies.repos` 주석) |
| 카메라가 `no camera found with serial: 25320907` 뒤 죽는다 | USB 가 빠졌거나 다른 카메라다 | USB3 케이블 확인. 다른 카메라면 오류 메시지에 나온 시리얼로 `camera_serial:=번호` 를 붙인다 |
| 라이다 노드가 `Checksum error` 뒤 `YdDataStream: read past end of buffer` 로 죽는다 (`exit code -6`) | `tea.yaml` 에 `intensity_bit` 가 없으면 SDK 가 비트 수를 추측하다가 죽는다. TEA 는 16 비트 | `tea.yaml` 의 `intensity_bit: 16` 확인 후 bringup 다시 빌드. 그래도 죽으면 2초 뒤 자동으로 다시 뜬다(`respawn`). 계속 죽으면 라이다 전원을 껐다 켠다 |
| 드라이버 빌드 실패 (`ydlidar_sdk`) | SDK를 찾지 못했다 | [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) 안내대로 시스템에 설치한 뒤 `./scripts/build.sh --packages-skip f1tenth_stack ydlidar_sdk` |
| 젯슨에서 `git push` 가 비밀번호를 묻거나 실패한다 | GitHub 인증이 없다 | 노트북 VS Code 로 접속해 키를 넘겨 쓴다 ([vscode_ubuntu.md](docs/setup/vscode_ubuntu.md), [vscode_wsl.md](docs/setup/vscode_wsl.md)) |

</details>
