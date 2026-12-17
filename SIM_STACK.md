# 시뮬레이터로 풀스택 구동하기

차 없이 개발 PC에서 시뮬레이터 [f1sim_ms](https://github.com/leemyungsub324/f1sim_ms) 를 띄우고, 실차와 같은 우리 노드(`stack.launch.py`)를 붙여 달리는 방법이다.
시뮬레이터가 `/scan`, `/flir_camera/image_raw` 를 내고 `/drive` 를 받으므로 우리 노드는 고치지 않고 그대로 쓴다. 실차 절차는 [FULLSTACK.md](FULLSTACK.md).

> **12/2 기준: AUTO 로 3바퀴 연속 완주한다** (랩 40~42 s, 멈춤 0회, 시연 트랙을 복원한 `autolab_track`).
> 그때까지 고친 것과 이유는 `git log` 의 "시뮬 1~5단계" 커밋과 [docs/archive/week14_LIDAR_old.md](docs/archive/week14_LIDAR_old.md) 1절에 있다.

> 12/17 최종 시연 결과와 확정된 값은 [docs/final_2026-12-17.md](docs/final_2026-12-17.md).

## 한눈에 보기

터미널 두 개를 연다.

```bash
# 터미널 1: 시뮬레이터 (rviz 창이 뜬다)
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros autolab_sim_launch.py
```

```bash
# 터미널 2: 우리 노드
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash      # zsh는 setup.zsh
ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO
```

**시뮬레이터에는 조이스틱 RB(자율 ON/OFF)가 없다.** 터미널 2를 띄우는 순간 차가 움직인다. 멈추려면 터미널 2에서 `Ctrl-C`.
끝나면 아래 명령으로 남은 노드까지 모두 끈다. 터미널을 그냥 닫으면 노드가 남아 다음 실행과 같은 토픽에 겹쳐 쓴다.

```bash
cd ~/2026AUTOLAB_team2
./scripts/stop_stack.sh --sim     # 우리 노드 + 시뮬레이터. 우리 노드만이면 --sim 을 뺀다
```

<details>
<summary>두 터미널이 띄우는 노드</summary>

| 띄우는 것 | 노드 |
| --- | --- |
| 터미널 1 `autolab_sim_launch.py` (f1sim_ms) | gym_bridge(차량 동역학, 라이다, 충돌), fake_camera(3D 장면 → 카메라 영상), track_markers(rviz 3D), map_server, rviz |
| 터미널 2 `stack.launch.py` (우리 레포) | scan_filter, lane_detector, wall_follow, gap_follow, lane_follow, mode_manager + 기본은 dwa_planner / `planner:=wall_gap` 면 wall_planner, gap_planner |

</details>

<details>
<summary>실차와 다른 점 (트랙, LiDAR, 카메라, /drive, odom, RECOVER, 파라미터)</summary>

| | 실차 (`race.launch.py`) | 시뮬레이터 (`autolab_sim_launch.py`) |
| --- | --- | --- |
| 트랙 | 시연 트랙 | `autolab_track`: 11/26 사진 4장으로 복원한 시연 트랙. 덕트, 노란 테이프, 박스 2개. 위치 오차 ±10 cm 안팎 |
| LiDAR | TEA 300°, 약 20 Hz (설정 30), 노이즈·드롭아웃 (검은 덕트에서 많이 빠진다) | TEA 흉내: 300°, 1250빔, 40 Hz, 노이즈·드롭아웃 없음 |
| 카메라 | FLIR 실영상 | 가상 카메라 약 16 Hz. 바닥 타일과 테이프만 그린 단순한 장면이다 |
| `/drive` 가는 곳 | ackermann_mux → VESC (RB 로 자율 ON 일 때만) | 시뮬레이터가 바로 받는다 (자율 ON/OFF 없음) |
| 속도 측정 (AEB용) | `/odom` (VESC) | `/ego_racecar/odom` |
| AEB 뒤 후진 (RECOVER) | fast 켜짐, safe 꺼짐 (12/10 VESC 후진 확인) | 켜짐 |
| 파라미터 | `safe.yaml` + `fast.yaml` | `safe.yaml` + `sim.yaml` (형상·속도는 safe 와 같고 odom 토픽과 RECOVER 만 다르다) |

</details>

**시뮬 통과 = 실차 통과가 아니다.** 같은 파라미터로 시뮬에서 먼저 통과시키고, 실차 bag 으로 다시 확인한다.

## ROS 도메인

시뮬레이터도 `ROS_DOMAIN_ID=2` 여야 우리 노드와 서로 보인다.

- `stack.launch.py` 와 `scripts/sim_watch.py` 는 터미널 설정과 상관없이 도메인 2로 뜬다.
- **시뮬레이터(터미널 1)와 `ros2 topic`, rviz 는 터미널 값을 따른다.** 터미널 1에서 `export ROS_DOMAIN_ID=2` 를 빼먹으면 우리 노드가 `STOP: no scan` 을 낸다.
- 같은 네트워크의 다른 팀 시뮬레이터와 섞이지 않게 하는 것도 도메인이다.

## 1. 처음 한 번만

### 1-1. 우리 레포 빌드

```bash
cd ~/2026AUTOLAB_team2
./scripts/build.sh --packages-up-to bringup   # 개발 PC는 드라이버 없이 빌드
```

### 1-2. 시뮬레이터 설치

```bash
cd ~ && git clone https://github.com/leemyungsub324/f1sim_ms.git       # ~/f1sim_ms 에 받는다
cd ~/f1sim_ms
pip3 install "gym==0.19.0" "pyglet<1.5" pyopengl transforms3d "numpy<2" # 파이썬 의존성 (이미 있으면 넘어간다)
sudo apt install -y python3-tk ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
     ros-humble-ackermann-msgs ros-humble-xacro ros-humble-robot-state-publisher  # 브리지·장애물 생성기에 필요
python3 setup.py build_ext --inplace                                    # C++ 시뮬 코어 컴파일
bash -c 'source /opt/ros/humble/setup.bash && colcon build --symlink-install --base-paths f1tenth_gym_ros'  # ROS 브리지 빌드
echo 'export PYTHONPATH=$HOME/f1sim_ms/gym:$PYTHONPATH' >> ~/.bashrc    # 시뮬 코어를 어디서든 import (zsh는 ~/.zshrc)
```

새 터미널에서 확인한다. `/home/<이름>/f1sim_ms/gym/...` 이 나오면 된다.

```bash
python3 -c "import f110_gym; print(f110_gym.__file__)"
```

- **f1sim_ms 의 `./install.sh` 는 쓰지 않는다.** numpy를 2.x로 올려서 ROS Humble의 `cv_bridge` (우리 `lane_detector`)가 깨진다. 위 순서는 numpy 1.x 그대로 돈다.
- 예전 `~/f1tenth_ws` 도 `f1tenth_gym_ros` 라는 같은 이름의 패키지를 갖고 있다. **한 터미널에서 `~/f1tenth_ws/install/setup.bash` 와 섞어 source 하지 않는다.**
- f1sim_ms 를 업데이트하면(`git pull`) `build_ext --inplace` 와 `colcon build` 를 다시 한다.

## 2. 달리기

1. 터미널 1로 시뮬레이터를 띄운다. rviz에 덕트, 테이프, 박스, 차가 보인다. 차는 오른쪽 덕트 통로 가운데 (4.70, −1.50)에서 위(+y)를 보고, 반시계로 돈다.
2. 터미널 2로 우리 노드를 띄운다. 제어기 하나만 보려면 `force_mode:=GAP` 이나 `WALL` (4절).
3. 다른 터미널에서 [주행 감시](#3-주행-감시-랩-타임과-멈춘-곳)를 돌리거나 [상태를 확인](#4-상태-확인)한다.
4. 차를 처음 자리로 돌리려면 rviz 위쪽의 **2D Pose Estimate** 를 누르고, 맵에서 위치를 클릭한 채 진행 방향으로 드래그한다. 명령으로는 아래처럼 한다.
5. 끝나면 `./scripts/stop_stack.sh --sim`.

```bash
# 차를 시작 자세 (4.70, -1.50, 90°) 로 옮긴다. x, y, 방향(z, w = sin, cos(yaw/2))만 바꿔 다른 곳에도 놓을 수 있다
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '{header: {frame_id: map}, pose: {pose: {position: {x: 4.70, y: -1.50}, orientation: {z: 0.7071, w: 0.7071}}}}'
```

<details>
<summary>자주 쓰는 출발 자리 (x, y, 방향)</summary>

| 자리 | x, y, 방향 | 용도 |
| --- | --- | --- |
| 시작 (오른쪽 덕트 통로) | 4.70, −1.50, 90° | 한 바퀴. `sim_watch` 의 기본 출발선 |
| 위쪽 덕트, 박스 앞 | 4.60, 1.75, 172° | GAP·장애물 회피 |
| 왼쪽 덕트 끝 (차선 구간 입구) | −1.30, −0.50, 270° | WALL → LANE |
| 차선 아래쪽 | 2.50, −4.90, 0° | LANE, 직각 코너, 덕트 입구 진입 |

</details>

녹화: Ubuntu 화면 녹화(`Print` 키 → 녹화 버튼)로 rviz 창을 찍으면 발표 영상이 된다.

## 3. 주행 감시: 랩 타임과 멈춘 곳

두 launch를 띄운 채로 다른 터미널에서 실행한다. 도메인은 스크립트가 직접 2로 정한다.

```bash
cd ~/2026AUTOLAB_team2
source install/setup.bash
python3 scripts/sim_watch.py --laps 3            # 차를 시작 자세에 놓고 3바퀴. 3초 넘게 서면 그 자리를 적고 시작 자세로 되돌린다
```

끝나면 이런 요약이 나온다. **멈춤 0회 + 랩 3회면 0으로 끝난다** (mission_plan 의 "3바퀴 연속").

```text
== sim_watch 요약 ==
감시 시간 122.5 s, 최고 속도 1.00 m/s
랩 3회: 41.7, 40.9, 40.0 s (최고 40.0 s)
모드 비율: GAP 18%, LANE 32%, RECOVER 3%, STOP 4%, WALL 43%
멈춤 0회
```

<details>
<summary><code>sim_watch.py</code> 옵션</summary>

| 옵션 | 뜻 |
| --- | --- |
| `--laps N` | N바퀴 돌면 끝 |
| `--duration S` | 최대 S초 (기본 120) |
| `--start X Y YAW` | 다른 출발 자세 (m, m, rad). 랩도 이 자리를 지날 때 센다 |
| `--no-reset --on-stuck wait` | 차를 옮기지 않고 지켜보기만 |
| `--on-stuck quit` | 처음 멈추면 끝 (멈춘 자리를 바로 보고 싶을 때) |

</details>

멈춤 줄의 `직전 WALL  STOP: aeb` 는 "WALL 로 달리다 AEB 로 섰다"는 뜻이다. 이유는 [문제 해결](#문제-해결) 표에서 찾는다.
`RECOVER` 비율이 크면 AEB 로 섰다가 후진으로 빠져나오는 곳이 있다는 뜻이다. 실차는 `fast` 에서만 후진하고 `safe` 는 그대로 선다. 0에 가까울수록 좋다.

### 3-1. ROS 없이 더 빠르게: `tools/sim_check`

라이다 구간(덕트)만 볼 때는 ROS 없이 시뮬레이터 코어에 우리 core 함수를 그대로 이어 **3초 만에** 돌릴 수 있다.
같은 맵, 같은 가상 TEA, 같은 파라미터(safe + sim)다. 카메라가 없어서 LANE 은 못 본다 (덕트 구간 끝에서 멈춘다).

```bash
cd ~/2026AUTOLAB_team2
python3 tools/sim_check/run.py                               # 시작점에서 AUTO(WALL/GAP), 덕트 구간을 끝까지
python3 tools/sim_check/run.py --mode WALL --plot /tmp/wall.png   # 지나간 길을 맵 위에 그린다 (파랑 WALL, 초록 GAP, 빨강 STOP, 주황 RECOVER)
python3 tools/sim_check/run.py --start 4.6 1.75 3.0 --duration 10
```

파라미터를 바꿀 때마다 이것으로 먼저 보고, 좋아지면 ROS 시뮬에서 `sim_watch` 로 확인한다.

## 4. 상태 확인

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash                 # zsh는 setup.zsh
ros2 topic hz /scan                       # 시뮬레이터가 내는 스캔, 약 40 Hz
ros2 topic hz /scan_filtered              # scan_filter 를 거친 스캔, 약 40 Hz
ros2 topic hz /flir_camera/image_raw      # 가상 카메라, 약 16 Hz
ros2 topic echo /mode --field data        # LANE, WALL, GAP, STOP, RECOVER
ros2 topic echo /lane_state --field valid # 차선 구간에서 true
ros2 topic echo /drive --field drive      # mode_manager 가 시뮬레이터에 보내는 명령. RECOVER 일 때 speed 가 음수
ros2 topic echo /ego_racecar/odom --field twist.twist.linear.x   # 시뮬 차의 실제 속도
```

rviz에서 우리 스캔을 겹쳐 보려면 왼쪽 아래 `Add` → `By topic` → `/scan_filtered` → `LaserScan`. BEV 영상은 `/lane_bev` → `Image`.

## 5. 구성 고르기

| 하고 싶은 것 | 터미널 2 명령 |
| --- | --- |
| **전체 (DWA, 기본)** | **`ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO`** |
| 전체 (wall + gap) | `ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO planner:=wall_gap` |

- 어느 구성이든 AEB 는 동작한다. 제어기 하나만 시험하려면 `force_mode:=WALL|GAP|LANE` 을 쓴다. 그 모드에서 다른 모드로 넘어가지 않으므로, 예를 들어 GAP 만 띄우면 차선 구간에서 트랙 밖으로 나간다.
- **시뮬에서는 코스 기억(`course:=cw|ccw`)이 동작하지 않는다.** `dwa_planner` 는 이동 거리를 `/odom`, 회전을 `/sensors/imu` 로 미는데, 시뮬레이터는 `/ego_racecar/odom` 만 내고 IMU 는 없다. DWA 만 시험한다.

<details>
<summary>시뮬레이터 인자 (터미널 1): 시작 위치, 카메라, rviz, 가상 TEA</summary>

| 시뮬레이터 인자 (터미널 1) | 기본값 | 뜻 |
| --- | --- | --- |
| `sx`, `sy`, `stheta` | track.yaml 의 start (4.70, −1.50, 1.5708) | 시작 위치 (m, m, rad) |
| `camera` | `true` | `false` 면 가상 카메라를 끈다 (LANE 못 씀, CPU 절약) |
| `camera_rate` | `20.0` | 가상 카메라 Hz. 느린 PC 에서는 실제로 이보다 낮다 |
| `rviz` | `true` | `false` 면 창 없이 돈다 |
| `scan_fov`, `scan_beams` | 5.236 rad, 1250 | 가상 TEA 시야와 빔 수 |

</details>

### 5-1. 장애물 배치 바꾸기

박스는 `~/f1sim_ms/f1tenth_gym_ros/maps/autolab_track.track.yaml` 의 `obstacles:` 에 있다 (지금 위쪽 덕트에 2개).
고친 뒤 맵을 다시 만들고 터미널 1만 다시 띄운다. `tools/sim_check` 도 같은 맵을 읽는다.

```bash
cd ~/f1sim_ms
python3 tools/autolab_track/build_track.py      # track.yaml → 2D 점유맵 (autolab_track.png)
git diff --stat                                 # 원래대로 돌리려면 git checkout f1tenth_gym_ros/maps tools/autolab_track
```

### 5-2. 다른 맵 (파이프 맵, Levine)

autolab 트랙이 아닌 맵은 `obstacle_sim_launch.py` 로 띄운다. 이 launch 는 **카메라가 없고 라이다가 270°** 다.
장애물 생성기로 맵을 만드는 법은 [docs/archive/week12_LIDAR.md](docs/archive/week12_LIDAR.md) 4-1절.

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros obstacle_sim_launch.py map_path:=$HOME/sim/maps/pipe_obs map_img_ext:=.png sx:=2.0 sy:=0.6 stheta:=0.0
```

- `map_path` 는 **확장자 없이 절대 경로**. 시작 포즈를 정하지 않으면 (0, 0)에서 시작하는데, 파이프 맵에서 그곳은 벽 속이다.
- `sim.yaml` 의 형상 값은 autolab 트랙(통로 폭 1.2~1.3 m)에 맞다. 통로 폭이 다른 맵이면 `wall_planner.half_width`(폭의 절반), `max_wall_dist`, `mode_manager.wall_max_dist` 를 맵에 맞춘다.

## 문제 해결

우리 launch 터미널(터미널 2)의 `STOP:` / `RECOVER:` 로그가 차가 멈춘 이유다. `sim_watch` 요약의 멈춤 줄에도 같은 이유가 나온다.

<details>
<summary>증상별 원인과 해결 (STOP 이유, 도메인, 설치, 맵, 카메라)</summary>

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `STOP: no scan` | 시뮬레이터 터미널의 도메인이 다르다 | 터미널 1을 `export ROS_DOMAIN_ID=2` 후 다시 띄운다. `ros2 topic hz /scan` 으로 확인 |
| `STOP: no command from GAP` (또는 `WALL`, `LANE`) | 그 제어기 노드가 죽었거나 명령을 끊었다 | 로그를 위로 올려 에러를 찾는다. `LANE` 이면 차선을 1초 넘게 잃은 것이다 (lane_follow 가 명령을 끊는다) |
| `STOP: aeb` 뒤 `RECOVER: aeb, try 1/3` | 앞이 막혀 AEB 로 섰고, 풀리지 않아 짧게 후진한다 | 정상 동작이다. 같은 자리에서 매번 나오면 그 구간의 계획·속도를 고친다 |
| `STOP: aeb, recover failed 3/3` | 후진을 3번 해도 앞이 안 비었다 | 2D Pose Estimate 로 차를 빈 곳에 다시 놓는다. 자리를 적어 둔다 |
| 같은 이름 노드가 둘, 토픽이 이상하다 | 예전 launch 의 노드가 남아 같은 토픽에 낸다 | `./scripts/stop_stack.sh --sim` 후 다시 띄운다. 스크립트가 ros2 데몬도 다시 띄운다 |
| `ros2 topic list` 가 없는 토픽을 보여 준다 | ros2 데몬이 예전 목록을 기억한다 | `./scripts/stop_stack.sh` (데몬을 다시 띄운다) |
| `/lane_state` 가 계속 `valid: false` | 가상 카메라가 꺼졌거나, 차가 차선 구간에 없다 | `ros2 topic hz /flir_camera/image_raw`. `obstacle_sim_launch.py` 에는 카메라가 없다 |
| 차가 시작하자마자 벽에 붙어 안 움직인다 | 시작 위치가 벽 속이다 | `sx`, `sy` 를 통로 안으로 |
| `ModuleNotFoundError: No module named 'f110_gym'` | PYTHONPATH 줄이 이 터미널에 없다 | 새 터미널을 열거나 `export PYTHONPATH=$HOME/f1sim_ms/gym:$PYTHONPATH` |
| `No module named 'f110_gym._cpp_backend'` | C++ 코어를 빌드하지 않았다 | `cd ~/f1sim_ms && python3 setup.py build_ext --inplace` |
| `Package 'f1tenth_gym_ros' not found` 또는 launch 파일이 없다 | 브리지를 빌드하지 않았거나, 예전 `~/f1tenth_ws` 를 source 했다 | 새 터미널에서 `source ~/f1sim_ms/install/setup.bash` 만. 없으면 1-2절 `colcon build` |
| 맵이 안 뜨고 `FileNotFoundError ... .png` | `map_path` 에 확장자를 붙였거나 상대 경로다 | `map_path:=$HOME/sim/maps/pipe_obs` (확장자 없이, 절대 경로) |
| `lane_detector` 가 cv_bridge·numpy 에러로 죽는다 | numpy 2.x가 깔렸다 (`./install.sh` 를 썼다) | `pip3 install "numpy<2"` |
| `pip3 install gym==0.19.0` 이 `error in gym setup command` | setuptools가 너무 새것이다 | `pip3 install "setuptools<66" "wheel<0.40"` 후 다시 |
| 차가 우리 명령과 다르게 움직인다 | 키보드 조종(`teleop_twist_keyboard`)이 `/cmd_vel` 로 같이 들어온다 | 키보드 조종 노드를 끈다 |
| 가상 카메라가 10 Hz 아래로 느리다 | PC 가 렌더링을 못 따라간다 | `camera_rate:=10` 이나 `rviz:=false`. 라이다 구간만 볼 때는 `camera:=false` |

</details>
