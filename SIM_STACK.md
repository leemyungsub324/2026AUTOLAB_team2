# 시뮬레이터로 풀스택 구동하기

차 없이 개발 PC에서 시뮬레이터 [f1sim_ms](https://github.com/leemyungsub324/f1sim_ms) 를 띄우고, 실차와 같은 우리 노드(`stack.launch.py`)를 붙여 달리는 방법이다.
시뮬레이터가 `/scan` 을 내고 `/drive` 를 받으므로 우리 노드는 고치지 않고 그대로 쓴다. 실차 절차는 [FULLSTACK.md](FULLSTACK.md).

> **11/26에 시연 트랙 시뮬레이터(`autolab_sim_launch.py`)로 연결을 다시 확인했다.** 시뮬레이터 `/scan` (40 Hz)과 가상 카메라 (약 18 Hz)가 `/scan_int` (80 Hz)로 합쳐지고, 그것이 제어기와 `mode_manager` 로 간다.
> gap·wall 함수가 아직 비어 있어서 **실제로 달리는 것은 아직 못 봤다.** 함수를 구현한 사람이 처음 달려 보고, 막힌 곳을 [문제 해결](#문제-해결)에 적어 준다.

## 꼭 알아 둘 두 가지

1. **source 파일은 셸에 맞춰야 한다.** zsh에서 `setup.bash` 를 source 하면 `no such file or directory: .../setup.sh` 와 `Package 'f1tenth_gym_ros' not found` 가 난다.
   아래 명령은 `setup.$(basename $SHELL)` 로 적었다. bash면 `setup.bash`, zsh면 `setup.zsh` 가 된다.
2. **시뮬레이터는 numpy 2, 우리 노드는 numpy 1을 쓴다.** numpy 2는 `~/.local` 에만 깔고 ([1-2절](#1-2-시뮬레이터-설치)), 우리 launch 앞에 `PYTHONNOUSERSITE=1` 을 붙인다. 그러면 우리 노드는 `~/.local` 을 무시하고 ROS의 numpy 1을 쓴다.
   붙이지 않으면 `lane_detector` 가 cv_bridge·numpy 에러로 죽는다.

## 한눈에 보기 (시연 트랙 + 가상 카메라)

f1sim_ms 의 `autolab_sim_launch.py` 는 시연 트랙(덕트, 테이프, 장애물)과 가상 카메라 `/flir_camera/image_raw` 를 낸다. 터미널 두 개를 연다.

```bash
# 터미널 1: 시뮬레이터 (rviz 창이 뜬다)
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.$(basename $SHELL)
source ~/f1sim_ms/install/setup.$(basename $SHELL)
ros2 launch f1tenth_gym_ros autolab_sim_launch.py
```

```bash
# 터미널 2: 우리 노드. mount_tf:=true 는 시뮬레이터에 없는 base_link → laser, camera TF 를 낸다 (local_grid 가 필요하다)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.$(basename $SHELL)
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true
```

**시뮬레이터에는 조이스틱 RB(데드맨)가 없다.** 터미널 2를 띄우는 순간 차가 움직인다. 멈추려면 터미널 2에서 `Ctrl-C`.

| 띄우는 것 | 노드 |
| --- | --- |
| 터미널 1 `autolab_sim_launch.py` (f1sim_ms) | gym_bridge(시뮬레이터 본체), map_server, fake_camera, track_markers(3D 트랙), rviz |
| 터미널 2 `stack.launch.py` (우리 레포) | scan_filter, lane_detector, local_grid, wall_follow, gap_follow, lane_follow, mode_manager |

자세한 것은 [docs/reactive.md](docs/reactive.md).

시연 트랙 시뮬레이터에서 자주 쓰는 인자 (터미널 1):

| 인자 | 기본값 | 뜻 |
| --- | --- | --- |
| `sx`, `sy`, `stheta` | 트랙 파일의 `start` | 시작 위치 (m, m, rad). 예: 차선 구간에서 시작 `sx:=-1.2 sy:=-3.4 stheta:=-1.5708` |
| `camera` | `true` | `false` 면 가상 카메라를 끈다 |
| `camera_rate` | `20.0` | 카메라 주기 (Hz). 컴퓨터가 느리면 `10.0` |
| `rviz` | `true` | `false` 면 rviz 와 3D 트랙 없이 돈다 |

라이다는 YDLIDAR TEA를 흉내 낸다 (300°, 1250빔, 후륜축에서 0.27 m).

## 파이프 맵 시뮬레이터 (카메라 없음)

직접 만든 파이프 맵에 박스를 놓고 LiDAR 제어기만 시험한다. 맵은 [1-3절](#1-3-파이프-맵-만들기)에서 만든다.

```bash
# 터미널 1
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.$(basename $SHELL)
source ~/f1sim_ms/install/setup.$(basename $SHELL)
ros2 launch f1tenth_gym_ros obstacle_sim_launch.py map_path:=$HOME/sim/maps/pipe_obs map_img_ext:=.png sx:=2.0 sy:=0.6 stheta:=0.0
```

```bash
# 터미널 2
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.$(basename $SHELL)
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP
```

| 파이프 맵 시뮬레이터 인자 (터미널 1) | 기본값 | 뜻 |
| --- | --- | --- |
| `map_path` | f1sim_ms `config/sim.yaml` 값 | 맵 경로. **확장자 없이 절대 경로** (`$HOME/sim/maps/pipe_obs`) |
| `map_img_ext` | 〃 | 맵 그림 확장자. 파이프 맵은 `.png` |
| `sx`, `sy`, `stheta` | 〃 | 시작 위치 (m, m, rad). 장애물 생성기에서 정한 값과 맞춘다 |
| `rviz` | `true` | `false` 면 창 없이 돈다 |

## 실차와 다른 점

| | 실차 (`race.launch.py`) | 시연 트랙 시뮬 (`profile:=autolab`) | 파이프 맵 시뮬 (`profile:=sim`) |
| --- | --- | --- | --- |
| LiDAR | TEA 300°, 약 20 Hz, 노이즈·드롭아웃 | 300°, 1250빔, 40 Hz, 노이즈 없음 | 270°, 1080빔, 40 Hz, 노이즈 없음 |
| 카메라 | FLIR | 가상 카메라 (약 18 Hz) | **없음.** `lane_detector` 는 떠 있지만 놀고, LANE 모드는 시험할 수 없다 |
| `/drive` 가는 곳 | ackermann_mux → VESC (RB 누를 때만) | 시뮬레이터가 바로 받는다 (데드맨 없음) | 〃 |
| 속도 측정 (AEB용) | `/odom` (VESC) | `/ego_racecar/odom` | 〃 |
| 센서 TF | `drivers.launch.py` | `mount_tf:=true` | 필요 없음 |
| 파라미터 | `safe.yaml` + `fast.yaml` | `safe.yaml` + `autolab.yaml` | `safe.yaml` + `sim.yaml` |

## ROS 도메인

시뮬레이터도 `ROS_DOMAIN_ID=2` 여야 우리 노드와 서로 보인다. (f1sim_ms 의 `Launch.md` 는 `ROS_DOMAIN_ID=0` 으로 적혀 있지만, 우리 팀은 2를 쓴다.)

- `stack.launch.py` 는 터미널 설정과 상관없이 도메인 2로 뜬다.
- **시뮬레이터(터미널 1)와 `ros2 topic`, rviz 는 터미널 값을 따른다.** 터미널 1에서 `export ROS_DOMAIN_ID=2` 를 빼먹으면 우리 노드가 `STOP: no scan` 을 낸다.
- 같은 네트워크에 실차(도메인 2)가 켜져 있으면 시뮬 명령이 실차로 갈 수 있다. 그럴 때는 모든 터미널에서 `export ROS_LOCALHOST_ONLY=1` 을 함께 해서 이 PC 안에서만 통신하게 한다.

## 1. 처음 한 번만

### 1-1. 우리 레포 빌드

```bash
cd ~/2026AUTOLAB_team2
./scripts/build.sh --packages-up-to bringup   # 개발 PC는 드라이버 없이 빌드
```

새 패키지가 추가된 브랜치(예: `local_grid`)로 바꾼 뒤에도 다시 빌드한다. 안 하면 `package 'local_grid' not found` 가 난다.

### 1-2. 시뮬레이터 설치

```bash
cd ~ && git clone https://github.com/leemyungsub324/f1sim_ms.git       # ~/f1sim_ms 에 받는다
cd ~/f1sim_ms
pip3 install --user "gym==0.19.0" "pyglet<1.5" pyopengl transforms3d "numpy>=2,<3" "opencv-python-headless>=4.10"  # 시뮬레이터용 파이썬 패키지를 ~/.local 에만 설치
sudo apt install -y python3-tk ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
     ros-humble-ackermann-msgs ros-humble-xacro ros-humble-robot-state-publisher  # 브리지·장애물 생성기에 필요
python3 setup.py build_ext --inplace                                    # C++ 시뮬 코어 컴파일 (numpy 2 기준)
bash -c 'source /opt/ros/humble/setup.bash && colcon build --symlink-install --base-paths f1tenth_gym_ros'  # ROS 브리지 빌드
echo 'export PYTHONPATH=$HOME/f1sim_ms/gym:$PYTHONPATH' >> ~/.$(basename $SHELL)rc   # 시뮬 코어를 어디서든 import
```

새 터미널에서 확인한다.

```bash
python3 -c "import f110_gym, numpy, cv2; print(f110_gym.__file__, numpy.__version__, cv2.__version__)"   # .../f1sim_ms/gym/..., 2.x, 4.10 이상
PYTHONNOUSERSITE=1 python3 -c "import numpy, cv2; print(numpy.__version__, cv2.__version__)"            # 1.21.5, 4.5.4 (우리 노드가 쓰는 것)
```

- f1sim_ms 는 numpy 2 를 요구한다 (`setup.py` 의 `numpy>=2.0.0`). ROS Humble 의 `cv_bridge` 와 apt `python3-opencv` 는 numpy 1용이다. 그래서 numpy 2 와 그에 맞는 OpenCV 를 `--user` 로 `~/.local` 에만 깔고, 우리 노드는 `PYTHONNOUSERSITE=1` 로 띄운다.
- **`sudo pip3 install` 은 쓰지 않는다.** 시스템 쪽 numpy 가 2.x 로 바뀌면 `PYTHONNOUSERSITE=1` 로도 우리 노드를 살릴 수 없다.
- 예전 `~/f1tenth_ws` 도 `f1tenth_gym_ros` 라는 같은 이름의 패키지를 갖고 있다. **한 터미널에서 `~/f1tenth_ws/install/setup.*` 와 섞어 source 하지 않는다.**
- f1sim_ms 를 업데이트하면(`git pull`) `build_ext --inplace` 와 `colcon build` 를 다시 한다. 새 노드(`fake_camera` 등)가 생겼을 때 빌드하지 않으면 `executable ... not found` 가 난다.

### 1-3. 파이프 맵 만들기

파이프 맵 시뮬레이터를 쓸 때만 한다. 우리 트랙과 비슷한 파이프 맵(폭 1.2 m 사각 고리)을 만들고, 장애물 생성기로 박스를 놓는다. 스크립트와 순서는 [TODO/week12_LIDAR.md](TODO/week12_LIDAR.md) 4-1절에 있다.

```bash
cd ~/sim && python3 make_pipe_map.py maps/pipe       # 빈 파이프 맵
export ROS_DOMAIN_ID=2
python3 ~/f1sim_ms/tools/obstacle_map_maker.py        # 박스를 찍고 시작 포즈를 정한 뒤 저장 → maps/pipe_obs.*
```

**시작 포즈를 꼭 정한다.** 정하지 않으면 (0, 0)에서 시작하는데, 파이프 맵에서 그곳은 벽 속이다.

### 1-4. 파라미터를 맵에 맞추기

`profile:=sim` 은 `safe.yaml` 위에 [src/bringup/config/sim.yaml](src/bringup/config/sim.yaml) 을 덮어쓴다. 지금 값은 Levine 복도(폭 약 2 m)용이다.
파이프 맵(폭 1.2 m)으로 달릴 때는 아래 값을 맵 폭에 맞춘다. `config/*.yaml` 만 바꿨으면 빌드 없이 터미널 2만 다시 띄운다.
시연 트랙(`profile:=autolab`)은 [src/bringup/config/autolab.yaml](src/bringup/config/autolab.yaml) 을 쓴다.

| `sim.yaml` 값 | Levine (지금) | 파이프 맵 (폭 1.2 m) 기준 |
| --- | --- | --- |
| `wall_follow.half_width` | 1.0 | 통로 폭의 절반 = 0.6 |
| `wall_follow.max_wall_dist` | 3.0 | 통로 폭보다 조금 크게 |
| `mode_manager.alongside_half_width` | 1.2 | 통로 폭의 절반 + 0.05 = 0.65 (`safe.yaml` 값) |

`wall_follow` 값은 `use_wall: true` 이거나 `force_mode:=WALL` 일 때만 쓰인다.

## 2. 달리기

1. 터미널 1로 시뮬레이터를 띄운다. rviz에 맵(시연 트랙은 3D 트랙과 카메라 창), 차가 보인다.
   파이프 맵은 장애물 생성기의 `적용 & 실행` 버튼을 눌러도 같은 명령이 실행된다 (로그: `/tmp/obstacle_sim_launch.log`).
2. 터미널 2로 우리 노드를 띄운다. 처음에는 `force_mode:=GAP` 이나 `WALL` 로 제어기 하나만 본다.
3. 다른 터미널에서 [상태를 확인](#3-상태-확인)한다.
4. 차를 처음 자리로 돌리려면 rviz 위쪽의 **2D Pose Estimate** 를 누르고, 맵에서 위치를 클릭한 채 진행 방향으로 드래그한다.
5. 박스 배치를 바꾸려면 장애물 생성기에서 고치고 `적용 & 실행` 을 다시 누른다. 시뮬레이터만 새 맵으로 다시 뜬다. 터미널 2는 그대로 둔다.
6. 끝나면 터미널 2, 터미널 1 순서로 `Ctrl-C`.

녹화: Ubuntu 화면 녹화(`Print` 키 → 녹화 버튼)로 rviz 창을 찍으면 Proposal 영상이 된다.

## 3. 상태 확인

두 launch를 띄운 채로 다른 터미널에서 실행한다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.$(basename $SHELL)
ros2 topic hz /scan                       # 시뮬레이터가 내는 스캔, 약 40 Hz
ros2 topic hz /scan_filtered              # scan_filter 를 거친 스캔, 약 40 Hz
ros2 topic hz /scan_int                   # local_grid 가 합친 스캔 (시연 트랙), 약 80 Hz
ros2 topic hz /flir_camera/image_raw      # 가상 카메라 (시연 트랙), 약 18 Hz
ros2 topic echo /mode --field data        # WALL, GAP, STOP
ros2 topic echo /drive --field drive      # mode_manager 가 시뮬레이터에 보내는 명령
ros2 topic echo /ego_racecar/odom --field twist.twist.linear.x   # 시뮬 차의 실제 속도
```

rviz에서 우리 스캔을 겹쳐 보려면 왼쪽 아래 `Add` → `By topic` → `/scan_filtered` (또는 `/scan_int`) → `LaserScan`.
카메라 영상만 따로 보려면 `ros2 run rqt_image_view rqt_image_view /flir_camera/image_raw`.

## 4. 구성 고르기

| 하고 싶은 것 | 터미널 2 명령 | 먼저 구현되어야 하는 함수 |
| --- | --- | --- |
| gap만 | `PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP` | `gap.py` |
| 벽 추종만 | `PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=WALL` | `wall.py` |
| WALL ↔ GAP 자동 전환 | `PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO` | 위 둘과 `cluster_scan`, `find_obstacles` |
| 시연 트랙 전체 (카메라 포함) | `PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true` | 위와 카메라 담당 함수 |
| core 함수만 빠르게 (ROS 없음) | `cd ~/sim && python3 sim_check.py gap --render` | 시험하는 제어기 ([week12_LIDAR.md](TODO/week12_LIDAR.md) 4-2절) |

어느 구성이든 AEB는 동작한다. 팀원 함수가 비어 있으면 차는 움직이지 않는다 (`STOP: NotImplementedError: ... 구현 필요` 가 계속 찍힌다).
`force_mode` 로 하나만 시험할 때, 아직 구현되지 않은 다른 제어기나 `lane_follow` 가 `process has died` 를 내고 종료되는 것은 정상이다.

## 문제 해결

우리 launch 터미널(터미널 2)의 `STOP:` 로그가 차가 멈춘 이유다.

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `/opt/ros/humble/setup.bash:.:11: no such file or directory: /home/<이름>/setup.sh` 다음에 `Package 'f1tenth_gym_ros' not found` | zsh 에서 `setup.bash` 를 source 했다 | `.bash` 대신 `.zsh` 를 source 한다. 위 명령처럼 `setup.$(basename $SHELL)` 를 쓰면 셸에 맞춰진다 |
| `STOP: no scan` | 시뮬레이터 터미널의 도메인이 다르다 | 터미널 1을 `export ROS_DOMAIN_ID=2` 후 다시 띄운다. `ros2 topic hz /scan` 으로 확인 |
| `STOP: no command from GAP` (또는 `WALL`) | 그 제어기 노드가 죽었다 | 로그를 위로 올려 `NotImplementedError: ... 구현 필요` 나 다른 에러를 찾는다 |
| `STOP: aeb` | 앞이 막혔다 | 2D Pose Estimate 로 차를 빈 곳에 다시 놓는다 |
| `package 'local_grid' not found` | 브랜치를 바꾼 뒤 우리 레포를 다시 빌드하지 않았다 | 1-1절 빌드를 다시 한다 |
| `lane_detector` 가 cv_bridge·numpy 에러 (`_ARRAY_API not found`, `numpy.core.multiarray failed to import`)로 죽는다 | 우리 노드가 `~/.local` 의 numpy 2 를 잡았다 | 터미널 2 launch 앞에 `PYTHONNOUSERSITE=1` 을 붙인다 |
| 시뮬레이터의 `fake_camera`, `track_markers` 가 바로 죽고 rviz 카메라 창이 `No Image` | 시뮬레이터가 apt OpenCV(numpy 1용)를 잡았다 | `pip3 install --user "opencv-python-headless>=4.10"`. 시뮬레이터 터미널에는 `PYTHONNOUSERSITE` 를 붙이지 않는다 |
| `executable 'fake_camera' not found` | f1sim_ms 를 업데이트한 뒤 다시 빌드하지 않았다 | 1-2절 `colcon build` 를 다시 한다 |
| 차가 시작하자마자 벽에 붙어 안 움직인다 | 시작 위치가 벽 속이다 | `sx`, `sy` 를 통로 안으로 (파이프 맵은 2.0, 0.6) |
| `ModuleNotFoundError: No module named 'f110_gym'` | PYTHONPATH 줄이 이 터미널에 없다 | 새 터미널을 열거나 `export PYTHONPATH=$HOME/f1sim_ms/gym:$PYTHONPATH` |
| `No module named 'f110_gym._cpp_backend'` | C++ 코어를 빌드하지 않았다 | `cd ~/f1sim_ms && python3 setup.py build_ext --inplace` |
| `Package 'f1tenth_gym_ros' not found` (bash 인데도) 또는 launch 파일이 없다 | 브리지를 빌드하지 않았거나, 예전 `~/f1tenth_ws` 를 source 했다 | 새 터미널에서 `source ~/f1sim_ms/install/setup.bash` 만. 없으면 1-2절 `colcon build` |
| 맵이 안 뜨고 `FileNotFoundError ... .png` | `map_path` 에 확장자를 붙였거나 상대 경로다 | `map_path:=$HOME/sim/maps/pipe_obs` (확장자 없이, 절대 경로) |
| 장애물 생성기에서 `워크스페이스 없음` | `~/f1sim_ms/install` 이 없다 | 1-2절 `colcon build` |
| 장애물 생성기로 띄운 시뮬레이터가 우리 노드와 안 보인다 | GUI를 띄운 터미널에 `ROS_DOMAIN_ID=2` 가 없었다 | GUI를 닫고 `export ROS_DOMAIN_ID=2` 한 터미널에서 다시 띄운다 |
| `pip3 install gym==0.19.0` 이 `error in gym setup command` | setuptools가 너무 새것이다 | `pip3 install --user "setuptools<66" "wheel<0.40"` 후 다시 |
| 카메라 영상이 끊기거나 느리다 | 컴퓨터가 렌더링을 못 따라간다 | `camera_rate:=10.0`, 또는 f1sim_ms `config/autolab_camera.yaml` 의 `solid_scale` 을 `0.35` 로 |
| 차가 우리 명령과 다르게 움직인다 | 키보드 조종(`teleop_twist_keyboard`)이 `/cmd_vel` 로 같이 들어온다 | 키보드 조종 노드를 끈다 |
| 벽 추종이 한쪽 벽에 붙어 달린다 | `sim.yaml` 이 Levine 복도 폭 값이다 | 1-4절 표대로 `half_width` 등을 맵 폭에 맞춘다 |
