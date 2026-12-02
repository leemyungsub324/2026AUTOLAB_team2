# 풀스택 구동 방법

차량의 Jetson에서 센서 드라이버와 우리 노드를 한 번에 띄워 달리는 방법이다. 명령은 전부 레포 루트에서 실행한다.

> **아직 실차에서 돌려 본 적이 없는 절차다.** 우리 노드는 PC에서 가짜 센서 데이터로 시험했지만, 드라이버 빌드와 하드웨어 연결은 Jetson에서 처음 확인한다. 막히면 [문제 해결](#문제-해결)을 본다.

## 한눈에 보기

```bash
cd ~/2026AUTOLAB_team2
export ROS_DOMAIN_ID=2
source install/setup.bash      # zsh는 setup.zsh
ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907
```

조이스틱 **RB를 누르고 있는 동안만** 자율주행한다. 손을 떼면 멈춘다.

### 단축 명령 `race` 와 `f110`

이 차의 Jetson `~/.bashrc` 에는 단축 명령 두 개가 있다 (12/1 기준).

| 명령 | 실제로 하는 일 | 쓰는 때 |
| --- | --- | --- |
| `race` | `cd $HOME/2026AUTOLAB_team2 && source install/setup.bash && export ROS_DOMAIN_ID=2 && ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907` | 우리 풀스택. 수동(LB)과 자율(RB) 모두 |
| `f110` | `cd $HOME/f1tenth_ws && source install/setup.bash && ros2 launch f1tenth_stack bringup_launch.py` | f1tenth 기본 스택. 수동 주행만 |

- **`race` 와 `f110` 을 동시에 켜지 않는다.** 둘 다 joy, joy_teleop, VESC 3개, ackermann_mux 를 같은 이름으로 띄운다. VESC 시리얼 포트를 둘이 잡으려 하고, mux 가 두 개라 한쪽이 정지를 내는 동안 다른 쪽이 주행 명령을 낼 수 있다.
- `f110` 은 우리 보정값(`motor_3300.yaml`, `vesc.yaml`), TEA 라이다, 카메라를 쓰지 않는다. 수동 주행도 `race` 를 띄우고 LB 로 하면 된다.
- 켜기 전에 다른 쪽이 꺼졌는지 확인한다. 아무것도 안 나와야 한다.

```bash
export ROS_DOMAIN_ID=2 && ros2 node list | grep -E "vesc_driver|joy"
```

- `race` 뒤에 인자를 붙이면 그대로 launch 로 간다. 예: `race use_camera:=false`, `race force_mode:=GAP`.
- 다른 Jetson 에 `race` 를 만들려면 아래를 한 번 실행하고 새 터미널을 연다.

```bash
echo "alias race='cd \$HOME/2026AUTOLAB_team2 && source install/setup.bash && export ROS_DOMAIN_ID=2 && ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907'" >> ~/.bashrc
```

| `race.launch.py` 가 띄우는 것 | 노드 |
| --- | --- |
| 드라이버 (`drivers.launch.py`) | TEA, 카메라, VESC 3개, ackermann_mux, 조이스틱 2개, static TF 2개 |
| 우리 노드 (`stack.launch.py`) | scan_filter, lane_detector, local_grid, wall_follow, gap_follow, lane_follow, mode_manager, (`use_model:=true` 면) lane_model |

주행 방식: 카메라 테이프와 LiDAR 를 합친 `/scan_int` 위의 GAP 하나로 전 구간을 달린다 (`use_wall: false`, 11/26 결정). LANE 은 `/scan_int` 가 끊겼을 때의 백업이다. 자세한 것은 [docs/reactive.md](docs/reactive.md).

## ROS 도메인

2조는 `ROS_DOMAIN_ID=2` 를 쓴다. 같은 네트워크의 다른 팀과 도메인이 같으면 토픽이 섞여서, **다른 팀의 `/drive` 명령이 우리 차로 들어올 수 있다.**

- `race`, `drivers`, `stack` launch와 `scripts/record_bag.sh` 는 터미널 설정과 상관없이 도메인 2로 뜬다.
- `ros2 topic`, `ros2 run`, rviz, 시뮬레이터는 터미널 값을 따른다. 그래서 터미널마다 `export ROS_DOMAIN_ID=2` 가 필요하다. 다른 노트북에서 볼 때도 마찬가지다.
- `scripts/setup.sh` 가 `~/.bashrc`, `~/.zshrc` 에 넣어 주므로, 실행한 PC의 새 터미널에는 자동으로 적용된다. `setup.sh` 를 쓰지 않는 PC는 직접 넣는다.

```bash
echo 'export ROS_DOMAIN_ID=2' >> ~/.bashrc   # zsh는 ~/.zshrc
```

## 1. 처음 한 번만

```bash
git clone https://github.com/leemyungsub324/2026AUTOLAB_team2.git ~/2026AUTOLAB_team2   # 레포를 받는다
cd ~/2026AUTOLAB_team2
./scripts/setup.sh    # 드라이버와 의존성 설치, 도메인 설정. sudo 비밀번호를 물어볼 수 있다
./scripts/build.sh    # 전체 빌드. 카메라 드라이버는 apt 버전을 쓰므로 빌드하지 않는다
```

- 다른 PC의 폴더를 통째로 복사하지 않는다. `build/`, `install/` 은 그 PC 전용이라 Jetson에서 꼬인다.
- 노트북에서 젯슨에 접속해 작업하려면(VS Code Remote-SSH, 비밀번호 없이 git push) [TODO/vscode_ubuntu.md](TODO/vscode_ubuntu.md) 또는 [TODO/vscode_wsl.md](TODO/vscode_wsl.md) 를 따른다.
- 하드웨어 연결과 보정은 [차량 구동 체크리스트](docs/car_bringup.md)를 순서대로 따른다. 고정 IP, VESC udev 규칙, LiDAR 방향, 모터 게인, 트랙 실측값이 여기 들어간다. **이 값을 맞추기 전에는 자율주행하지 않는다.**
- 코드를 받아 오면(`git pull`) 다시 `./scripts/build.sh` 한다. `config/*.yaml` 이나 `launch/*.py` 만 바뀌었어도 다시 빌드한다. 이 파일들은 `install/` 에 복사본으로 들어가서(12/1 Jetson 에서 확인), 빌드하지 않으면 launch 가 옛 값을 읽는다. bringup 만 바뀌었으면 `./scripts/build.sh --packages-select bringup` 으로 충분하다.
- 조이스틱을 쓰는 계정은 `input` 그룹에 있어야 한다. ssh 로만 접속하면 권한이 없어 `/joy` 가 나오지 않는다 ([문제 해결](#문제-해결)). 한 번만 하면 된다.

```bash
sudo usermod -aG input $USER   # 조이스틱 장치(/dev/input/event*) 읽기 권한. 다시 접속해야 적용된다
```

## 2. 달리기

1. 배터리를 연결하고 조이스틱을 켠다. **첫 구동은 바퀴를 띄운 상태**로 한다.
2. 위의 [한눈에 보기](#한눈에-보기) 명령으로 띄운다.
3. 다른 터미널에서 [상태를 확인](#3-상태-확인)한다. RB를 누르기 전에는 `/mode` 가 `GAP` 이어도 차는 서 있는 것이 정상이다.
4. 차를 트랙에 놓는다. 차선 구간에서 출발해도 그대로 둔다. 테이프가 `/scan_int` 의 벽이 되어 GAP 으로 달린다.
5. 차 옆에 사람을 두고 RB를 누른다. 위험하면 손을 뗀다.
6. 끝나면 RB를 놓고 launch 터미널에서 `Ctrl-C` 를 누른다.

| 조이스틱 | 동작 |
| --- | --- |
| 아무것도 안 누름 | 정지 |
| LB 누른 채 스틱 | 수동 주행 (최대 2 m/s) |
| RB 누른 채 | 자율주행 |

**주의**: 조이스틱 배터리가 떨어지거나 연결이 끊기면 정지 명령도 끊겨서, RB를 안 눌러도 자율주행 명령이 차로 전달된다. 달리기 전에 배터리를 확인한다.

## 3. 상태 확인

launch를 띄운 채로 다른 터미널에서 실행한다.

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash                 # zsh는 setup.zsh
ros2 topic echo /mode --field data        # WALL, GAP, LANE, STOP
ros2 topic hz /scan_filtered              # 약 20 Hz
ros2 topic hz /scan_int                   # local_grid 의 가상 스캔. 끊기면 LANE 백업
ros2 topic hz /flir_camera/image_raw      # 약 40 Hz
ros2 topic echo /lane_state --once        # 차선 인식 결과 (고전 검출의 waypoint)
ros2 topic hz /lane_waypoints_model       # use_model:=true 일 때 모델 출력
ros2 topic echo /drive --field drive      # mode_manager 가 내는 명령
```

## 4. 구성 고르기

| 하고 싶은 것 | launch 명령 | 먼저 구현되어야 하는 함수 |
| --- | --- | --- |
| 수동 주행, rosbag 수집 | `ros2 launch bringup drivers.launch.py camera_serial:=25320907` | 없음 |
| 벽 추종만 | `ros2 launch bringup race.launch.py use_camera:=false force_mode:=WALL` | `wall.py` |
| gap만 | `ros2 launch bringup race.launch.py use_camera:=false force_mode:=GAP` | `gap.py` |
| 차선만 (고전 검출) | `ros2 launch bringup race.launch.py camera_serial:=25320907 force_mode:=LANE` | `lane.py`, `lane_ctrl.py` |
| 차선만 (모델 포함) | 위 명령에 `use_model:=true` | 위와 같고, `models/current` 에 모델 |
| 전체 (GAP 으로 전 구간) | `ros2 launch bringup race.launch.py camera_serial:=25320907` | `gap.py`, `speed_from_front`, `cluster_scan`, `find_obstacles`. LANE 백업까지 쓰려면 `lane.py`, `lane_ctrl.py` |

어느 구성이든 AEB는 동작한다. 팀원 함수가 비어 있으면 차는 움직이지 않고, 로그에 비어 있는 함수 이름이 나온다.

`force_mode` 로 하나만 시험할 때, 아직 구현되지 않은 다른 제어기가 `process has died` 를 내고 종료되는 것은 정상이다. 시험 중인 제어기는 계속 돈다.

| 인자 | 값 | 기본값 | 뜻 |
| --- | --- | --- | --- |
| `profile` | `safe`, `fast` | `safe` | 파라미터 프로필. `safe.yaml` 위에 덮어쓴다 |
| `force_mode` | `AUTO`, `WALL`, `GAP`, `LANE` | `AUTO` | 모드 고정. `AUTO` 는 지금 GAP |
| `motor` | `3300`, `4100` | `3300` | 모터별 게인 (kV) |
| `use_model` | `true`, `false` | `false` | waypoint 모델 사용. false 면 고전 검출만으로 달린다 |
| `model_dir` | 폴더 | `models/current` | `model.onnx`, `meta.json` 위치. 레포 루트 기준 |
| `use_camera` | `true`, `false` | `true` | 카메라 드라이버 사용 여부 |
| `camera_serial` | 숫자 | 없음 | 이 차는 `25320907`. 다른 카메라면 아무 값을 넣는다. 드라이버 오류 메시지에 실제 시리얼이 나온다 |

## 5. 기록 남기기

launch를 띄운 채로 다른 터미널에서 실행하고, `Ctrl-C` 로 끝낸다. 도메인은 스크립트가 맞춰 준다.

```bash
./scripts/record_bag.sh all lap1                 # bags/lap1 에 저장. 프리셋 camera | lidar | motor | all
python3 scripts/extract_samples.py bags/lap1     # 테스트용 샘플을 data/samples/ 로 추출
python3 scripts/scan_report.py bags/lap1         # LiDAR 주파수, 유효 각도 범위, 구간별 유효 비율
python3 scripts/latency_report.py bags/lap1      # 스캔이 찍힌 뒤 /ackermann_cmd 까지의 지연 (ms)
python3 scripts/latency_report.py --live         # 위와 같은 것을 실시간으로. 차(Jetson)에서 돌린다
```

## 6. 차 없이 시험하기 (개발 PC)

시뮬레이터 [f1sim_ms](https://github.com/leemyungsub324/f1sim_ms) 로 우리 노드를 그대로 띄워 볼 수 있다. 시연 트랙 시뮬레이터(`autolab_sim_launch.py`)는 가상 카메라까지 내서 테이프 → `/scan_int` → GAP 전체를 볼 수 있다. 파이프 맵 시뮬레이터는 LiDAR만 있다.

| | A. gym만 (ROS 없음) | B. 시뮬레이터 + 우리 launch |
| --- | --- | --- |
| 시험하는 것 | core 함수 (`follow_gap`, `follow_walls`). `safe.yaml` 값을 그대로 읽는다 | 노드, 토픽, 모드 전환, AEB까지 전체 |
| 절차 | [TODO/week12_LIDAR.md](TODO/week12_LIDAR.md) 4절 (맵·장애물 만들기 포함) | **[SIM_STACK.md](SIM_STACK.md)** |
| 상태 | 11/19 맵·루프 동작 확인 | 11/26 시연 트랙 시뮬레이터 + 가상 카메라 → `/scan_int` → 우리 노드 연결 확인. 실제 주행은 함수 구현 후 |

## 문제 해결

launch 터미널의 `STOP:` 로그가 차가 멈춘 이유다.

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `ros2 topic list` 에 토픽이 안 보인다 | 터미널의 도메인이 다르다 | `echo $ROS_DOMAIN_ID` 가 `2` 인지 보고, 아니면 `export ROS_DOMAIN_ID=2` |
| 시뮬레이터와 연결이 안 되고 `STOP: no scan` | 시뮬레이터 터미널의 도메인이 다르다 | 시뮬레이터를 `export ROS_DOMAIN_ID=2` 후 다시 띄운다 |
| 우리가 띄우지 않은 노드가 보인다 | 다른 팀이 도메인 2를 쓴다 | `ros2 node list` 로 확인하고 그 팀과 번호를 조정한다 |
| `STOP: no scan` | LiDAR 스캔이 안 온다 | 이더넷 고정 IP 확인, `ros2 topic hz /scan` |
| `STOP: lidar blind` | 유효한 빔이 거의 없다 | LiDAR 전원과 가림 확인 |
| `STOP: aeb` | 앞이 막혀서 멈췄다 | 앞을 치우면 풀린다. 막힌 것이 없으면 `ttc_engage_s` 와 `/odom` 속도 확인 |
| `STOP: NotImplementedError: ... 구현 필요` | 함수가 아직 비어 있다 | 메시지의 담당자가 구현하거나, `force_mode` 로 다른 제어기를 시험 |
| `STOP: no command from GAP` (또는 `WALL`, `LANE`) | 그 제어기 노드가 죽었거나, LANE 백업에서 차선을 오래 잃었다 | 로그 위쪽의 오류를 본다. `LANE` 이면 `/lane_state` 와 local_grid 가 살아 있는지 확인 |
| `lane_model` 이 시작하자마자 죽는다 | 모델 폴더가 없거나 onnxruntime 이 없다 | `model_dir` 에 `model.onnx`, `meta.json` 확인. 차는 고전 검출로 계속 달린다 |
| 차선은 보이는데 엉뚱한 쪽으로 꺾는다 | 카메라 위치 값이 실제와 다르다 | rviz 에서 `/lane_bev` 를 본다. 두 테이프가 평행하고 간격이 실측과 같아야 한다. 아니면 `safe.yaml` 의 `cam_pitch_deg`, `cam_height_m` |
| 출발이 굼뜨거나 저속에서 모터가 떤다 | 가속 제한이 작거나 최저 속도가 낮다 | `safe.yaml` 의 `max_accel`, `min_speed` |
| `/mode` 는 정상인데 차가 안 움직인다 | RB를 안 눌렀거나 VESC 문제 | `ros2 topic hz /ackermann_cmd`, VESC 전원과 `/dev/sensors/vesc` 확인 |
| 차가 반대로 꺾거나 왼쪽 벽을 오른쪽으로 인식한다 | 보정이 안 됐다 | [체크리스트](docs/car_bringup.md) 2절과 4절 |
| 카메라 드라이버가 시작 2초 만에 `exit code -11` 로 죽는다 | 소스로 빌드한 드라이버가 남아 apt 드라이버의 libSpinnaker 4.2 와 섞였다 | `./scripts/setup.sh` 를 다시 실행한다. apt 드라이버를 깔고 소스 빌드본을 `~/team2_backup_flir` 로 옮긴다 (`dependencies.repos` 주석) |
| launch 직후 5초쯤 `STOP: no scan` | TEA 가 켜지는 중이다 (init 약 3초 + 시작 약 2.6초) | 정상이다. `Lidar has started!` 가 나올 때까지 기다린다. 이 사이에 `Ctrl-C` 하면 드라이버가 꼬여 죽는다 |
| 라이다 노드가 `Checksum error` 뒤 `YdDataStream: read past end of buffer` 로 죽는다 (`exit code -6`) | `tea.yaml` 에 `intensity_bit` 가 없으면 SDK 가 0 비트로 시작해 비트 수를 추측하다가 죽는다. TEA 는 16 비트 | `tea.yaml` 의 `intensity_bit: 16` 확인 후 bringup 다시 빌드. 그래도 죽으면 2초 뒤 자동으로 다시 뜬다(`respawn`). 계속 죽으면 라이다 전원을 껐다 켠다 |
| `/joy` 가 `ros2 topic list` 에는 있는데 `echo` 하면 아무것도 안 나온다 | 계정이 `input` 그룹에 없어 `joy_node` 가 조이스틱을 못 열었다. launch 로그에 `Opened joystick` 이 없다 | `sudo usermod -aG input $USER` 후 ssh 를 다시 접속. `id \| grep input` 으로 확인 |
| 카메라가 `no camera found with serial:` (빈 값) 뒤 죽는다 | `camera_serial` 을 안 줬다 | `camera_serial:=25320907` 을 붙이거나 `race` 를 쓴다 |
| 노드가 두 개씩 보이거나 VESC 연결이 실패한다 | `f110` 과 `race` 를 같이 켰다 | 하나를 `Ctrl-C` 로 끈다 ([단축 명령](#단축-명령-race-와-f110)) |
| 종료할 때 `joy_teleop` 이 `rcl_shutdown already called` 를 낸다 | joy_teleop 드라이버의 버그 | 무시한다 |
| 조이스틱 조향이 왼쪽 끝에 고정된다 | F710 이 D 모드다. `joy_teleop.yaml` 은 X 모드 기준(조향 = 축 3) | 조이스틱 뒷면 스위치를 X 로 |
| 젯슨에서 `git push` 가 비밀번호를 묻거나 실패한다 | GitHub 인증이 없다 | 노트북 VS Code 로 접속해 키를 넘겨 쓴다 ([vscode_ubuntu.md](TODO/vscode_ubuntu.md), [vscode_wsl.md](TODO/vscode_wsl.md)) |
| 드라이버 빌드 실패 (`ydlidar_sdk`) | SDK를 찾지 못했다 | [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) 안내대로 시스템에 설치한 뒤 `./scripts/build.sh --packages-skip f1tenth_stack ydlidar_sdk` |
