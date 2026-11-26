# 시뮬레이터로 풀스택 구동하기

차 없이 개발 PC에서 시뮬레이터 [f1sim_ms](https://github.com/leemyungsub324/f1sim_ms) 를 띄우고, 실차와 같은 우리 노드(`stack.launch.py`)를 붙여 달리는 방법이다.
시뮬레이터가 `/scan` 을 내고 `/drive` 를 받으므로 우리 노드는 고치지 않고 그대로 쓴다. 실차 절차는 [FULLSTACK.md](FULLSTACK.md).

> **11/19에 연결까지 확인했다.** 시뮬레이터 → `/scan` → `scan_filter` → `/scan_filtered` (40 Hz) → 제어기 → `mode_manager` → `/drive` 가 이어진다.
> gap·wall 함수가 아직 비어 있어서 **실제로 달리는 것은 아직 못 봤다.** 함수를 구현한 사람이 처음 달려 보고, 막힌 곳을 [문제 해결](#문제-해결)에 적어 준다.

## 한눈에 보기

터미널 두 개를 연다.

```bash
# 터미널 1: 시뮬레이터 (rviz 창이 뜬다)
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros obstacle_sim_launch.py map_path:=$HOME/sim/maps/pipe_obs map_img_ext:=.png sx:=2.0 sy:=0.6 stheta:=0.0
```

```bash
# 터미널 2: 우리 노드
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash      # zsh는 setup.zsh
ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP
```

**시뮬레이터에는 조이스틱 RB(데드맨)가 없다.** 터미널 2를 띄우는 순간 차가 움직인다. 멈추려면 터미널 2에서 `Ctrl-C`.

| 띄우는 것 | 노드 |
| --- | --- |
| 터미널 1 `obstacle_sim_launch.py` (f1sim_ms) | gym_bridge(시뮬레이터 본체), map_server, rviz, 차 모양 표시 |
| 터미널 2 `stack.launch.py` (우리 레포) | scan_filter, lane_detector, wall_follow, gap_follow, lane_follow, mode_manager |

실차와 다른 점

| | 실차 (`race.launch.py`) | 시뮬레이터 |
| --- | --- | --- |
| LiDAR | TEA 300°, 약 20 Hz, 노이즈·드롭아웃 | 270°, 1080빔, 40 Hz, 노이즈 없음 |
| `/drive` 가는 곳 | ackermann_mux → VESC (RB 누를 때만) | 시뮬레이터가 바로 받는다 (데드맨 없음) |
| 카메라 | 있음 | **없음.** `lane_detector` 는 떠 있지만 영상이 안 와서 놀고, LANE 모드는 시험할 수 없다 |
| 속도 측정 (AEB용) | `/odom` (VESC) | `/ego_racecar/odom` (`config/sim.yaml` 이 바꿔 준다) |
| 파라미터 | `safe.yaml` + `fast.yaml` | `safe.yaml` + `sim.yaml` |

## 시연 트랙 시뮬레이터 (가상 카메라 포함)

f1sim_ms 의 `autolab_sim_launch.py` 는 시연 트랙(덕트, 테이프, 장애물)과 가상 카메라를 낸다. 카메라 구간까지 시험할 수 있다.

```bash
# 터미널 1
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash && source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros autolab_sim_launch.py
```

```bash
# 터미널 2. mount_tf:=true 는 시뮬레이터에 없는 base_link → laser, camera TF 를 낸다 (local_grid 가 필요하다)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash
ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true
```

자세한 것은 [docs/reactive.md](docs/reactive.md).

## ROS 도메인

시뮬레이터도 `ROS_DOMAIN_ID=2` 여야 우리 노드와 서로 보인다.

- `stack.launch.py` 는 터미널 설정과 상관없이 도메인 2로 뜬다.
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

### 1-3. 맵 만들기

우리 트랙과 비슷한 파이프 맵(폭 1.2 m 사각 고리)을 만들고, 장애물 생성기로 박스를 놓는다. 스크립트와 순서는 [TODO/week12_LIDAR.md](TODO/week12_LIDAR.md) 4-1절에 있다.

```bash
cd ~/sim && python3 make_pipe_map.py maps/pipe       # 빈 파이프 맵
export ROS_DOMAIN_ID=2
python3 ~/f1sim_ms/tools/obstacle_map_maker.py        # 박스를 찍고 시작 포즈를 정한 뒤 저장 → maps/pipe_obs.*
```

**시작 포즈를 꼭 정한다.** 정하지 않으면 (0, 0)에서 시작하는데, 파이프 맵에서 그곳은 벽 속이다.

### 1-4. 파라미터를 맵에 맞추기

`profile:=sim` 은 `safe.yaml` 위에 [src/bringup/config/sim.yaml](src/bringup/config/sim.yaml) 을 덮어쓴다. 지금 값은 Levine 복도(폭 약 2 m)용이다.
파이프 맵(폭 1.2 m)으로 달릴 때는 아래 값을 맵 폭에 맞춘다. `config/*.yaml` 만 바꿨으면 빌드 없이 터미널 2만 다시 띄운다.

| `sim.yaml` 값 | Levine (지금) | 파이프 맵 (폭 1.2 m) 기준 |
| --- | --- | --- |
| `wall_follow.half_width` | 1.0 | 통로 폭의 절반 = 0.6 |
| `wall_follow.max_wall_dist` | 3.0 | 통로 폭보다 조금 크게 |
| `mode_manager.wall_max_dist` | 3.0 | 〃 |
| `mode_manager.alongside_half_width` | 1.2 | 통로 폭 정도 |

## 2. 달리기

1. 터미널 1로 시뮬레이터를 띄운다. rviz에 맵, 박스, 차가 보인다.
   장애물 생성기의 `적용 & 실행` 버튼을 눌러도 같은 명령이 실행된다 (로그: `/tmp/obstacle_sim_launch.log`).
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
source install/setup.bash                 # zsh는 setup.zsh
ros2 topic hz /scan                       # 시뮬레이터가 내는 스캔, 약 40 Hz
ros2 topic hz /scan_filtered              # scan_filter 를 거친 스캔, 약 40 Hz
ros2 topic echo /mode --field data        # WALL, GAP, STOP
ros2 topic echo /drive --field drive      # mode_manager 가 시뮬레이터에 보내는 명령
ros2 topic echo /ego_racecar/odom --field twist.twist.linear.x   # 시뮬 차의 실제 속도
```

rviz에서 우리 스캔을 겹쳐 보려면 왼쪽 아래 `Add` → `By topic` → `/scan_filtered` → `LaserScan`.

## 4. 구성 고르기

| 하고 싶은 것 | 터미널 2 명령 | 먼저 구현되어야 하는 함수 |
| --- | --- | --- |
| gap만 | `ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP` | `gap.py` |
| 벽 추종만 | `ros2 launch bringup stack.launch.py profile:=sim force_mode:=WALL` | `wall.py` |
| WALL ↔ GAP 자동 전환 | `ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO` | 위 둘과 `cluster_scan`, `find_obstacles` |
| core 함수만 빠르게 (ROS 없음) | `cd ~/sim && python3 sim_check.py gap --render` | 시험하는 제어기 ([week12_LIDAR.md](TODO/week12_LIDAR.md) 4-2절) |

어느 구성이든 AEB는 동작한다. 팀원 함수가 비어 있으면 차는 움직이지 않는다.
`force_mode` 로 하나만 시험할 때, 아직 구현되지 않은 다른 제어기나 `lane_follow` 가 `process has died` 를 내고 종료되는 것은 정상이다.

| 시뮬레이터 인자 (터미널 1) | 기본값 | 뜻 |
| --- | --- | --- |
| `map_path` | f1sim_ms `config/sim.yaml` 값 | 맵 경로. **확장자 없이 절대 경로** (`$HOME/sim/maps/pipe_obs`) |
| `map_img_ext` | 〃 | 맵 그림 확장자. 파이프 맵은 `.png` |
| `sx`, `sy`, `stheta` | 〃 | 시작 위치 (m, m, rad). 장애물 생성기에서 정한 값과 맞춘다 |
| `rviz` | `true` | `false` 면 창 없이 돈다 |

## 문제 해결

우리 launch 터미널(터미널 2)의 `STOP:` 로그가 차가 멈춘 이유다.

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `STOP: no scan` | 시뮬레이터 터미널의 도메인이 다르다 | 터미널 1을 `export ROS_DOMAIN_ID=2` 후 다시 띄운다. `ros2 topic hz /scan` 으로 확인 |
| `STOP: no command from GAP` (또는 `WALL`) | 그 제어기 노드가 죽었다 | 로그를 위로 올려 `NotImplementedError: ... 구현 필요` 나 다른 에러를 찾는다 |
| `STOP: aeb` | 앞이 막혔다 | 2D Pose Estimate 로 차를 빈 곳에 다시 놓는다 |
| 차가 시작하자마자 벽에 붙어 안 움직인다 | 시작 위치가 벽 속이다 | `sx`, `sy` 를 통로 안으로 (파이프 맵은 2.0, 0.6) |
| `ModuleNotFoundError: No module named 'f110_gym'` | PYTHONPATH 줄이 이 터미널에 없다 | 새 터미널을 열거나 `export PYTHONPATH=$HOME/f1sim_ms/gym:$PYTHONPATH` |
| `No module named 'f110_gym._cpp_backend'` | C++ 코어를 빌드하지 않았다 | `cd ~/f1sim_ms && python3 setup.py build_ext --inplace` |
| `Package 'f1tenth_gym_ros' not found` 또는 `obstacle_sim_launch.py` 가 없다 | 브리지를 빌드하지 않았거나, 예전 `~/f1tenth_ws` 를 source 했다 | 새 터미널에서 `source ~/f1sim_ms/install/setup.bash` 만. 없으면 1-2절 `colcon build` |
| 맵이 안 뜨고 `FileNotFoundError ... .png` | `map_path` 에 확장자를 붙였거나 상대 경로다 | `map_path:=$HOME/sim/maps/pipe_obs` (확장자 없이, 절대 경로) |
| 장애물 생성기에서 `워크스페이스 없음` | `~/f1sim_ms/install` 이 없다 | 1-2절 `colcon build` |
| 장애물 생성기로 띄운 시뮬레이터가 우리 노드와 안 보인다 | GUI를 띄운 터미널에 `ROS_DOMAIN_ID=2` 가 없었다 | GUI를 닫고 `export ROS_DOMAIN_ID=2` 한 터미널에서 다시 띄운다 |
| `lane_detector` 가 cv_bridge·numpy 에러로 죽는다 | numpy 2.x가 깔렸다 (`./install.sh` 를 썼다) | `pip3 install "numpy<2"` |
| `pip3 install gym==0.19.0` 이 `error in gym setup command` | setuptools가 너무 새것이다 | `pip3 install "setuptools<66" "wheel<0.40"` 후 다시 |
| 차가 우리 명령과 다르게 움직인다 | 키보드 조종(`teleop_twist_keyboard`)이 `/cmd_vel` 로 같이 들어온다 | 키보드 조종 노드를 끈다 |
| 벽 추종이 한쪽 벽에 붙어 달린다 | `sim.yaml` 이 Levine 복도 폭 값이다 | 1-4절 표대로 `half_width` 등을 맵 폭에 맞춘다 |
