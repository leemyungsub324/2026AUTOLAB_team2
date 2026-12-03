# 📡 12주차 라이다 담당 TODO — 플래닝 (wall follow + gap follow)

> **목표**: SLAM·측위 없이 **매 스캔만 보고** 벽과 장애물을 구분하고, 파이프 구간은 wall follow, 장애물은 gap follow로 통과한다.
> **Proposal(11/26)에 넣을 것**: 장애물 시나리오 시뮬 영상, 벽/장애물 클러스터링 판정 그림, WALL ↔ GAP 전환 구조

| 단계 | 결과물 | 마감 |
| --- | --- | --- |
| 1. 지금 파이프라인 이해 | 이 문서 1절 | 11/20 |
| 2. gap follow 구현 (완주 백업) | `gap.py` 테스트 통과 | 11/22 |
| 3. 시뮬레이터에서 gap 검증 | 박스 맵 3바퀴 무충돌 영상 | 11/24 |
| 4. 클러스터링(벽/장애물 판정) 구현 | `scan_utils.py` 테스트 통과 | 11/25 |
| 5. 양쪽 벽 wall follow 구현 | `wall.py` 테스트 통과 | 11/29 |
| 6. 전체 모드 전환 시뮬 → 실차 | `stack.launch.py` 로 실차 파이프 구간 | 12/6 |

참고 자료: 교안 **AILAB 2–3주차** (PID wall follow, follow the gap, Sim-to-Real), 수업 코드 `github.com/ailab-hanyang/2026_lecture_ailab_wall_gap_follow`,
[docs/interfaces.md](../interfaces.md) (좌표·토픽 약속), [FULLSTACK.md](../../FULLSTACK.md),
시뮬레이터 `github.com/leemyungsub324/f1sim_ms` (장애물 생성기 포함, 4절)

---

## 1. 지금 파이프라인

### 1-1. 데이터 흐름

```text
YDLIDAR TEA ─/scan─► scan_filter ─/scan_filtered─┬─► gap_planner ──/path_gap──► gap_follow ──/drive_gap──┐
 (드라이버)         (장착 보정, 0→NaN)            ├─► wall_planner ─/path_wall─► wall_follow ─/drive_wall─┤
                                                   │      (local_planner: 계획)      (control: 추종)        ▼
                                                   └──────────────────► mode_manager ─/drive─► ackermann_mux ─► VESC
                                                    ① 클러스터링: 벽인가 장애물인가        (조이스틱 RB가 우선)
                                                    ② 모드 FSM: LANE / WALL / GAP
                                                    ③ AEB: TTC가 작으면 STOP (항상 우선)
```

- **계획과 추종이 나뉘어 있다.** `gap_planner`, `wall_planner` (local_planner) 는 목표점과 clearance 만 정하고, 조향각·속도는 `gap_follow`, `wall_follow` (control) 가 정한다. 라이다 담당 함수는 대부분 계획 쪽이다.
- **gap, wall 은 항상 같이 돈다.** 둘 다 매 스캔 명령을 낸다. 어느 쪽을 차에 보낼지는 `mode_manager` 가 고른다.
- **모드 전환 규칙** (조건이 N프레임 연속일 때만 바뀐다. 경계에서 깜빡이지 않게)

| 지금 | → 다음 | 조건 | 프레임 수 (`safe.yaml`) |
| --- | --- | --- | --- |
| WALL | GAP | 전방 통로 안에 **장애물** 클러스터 | `n_obstacle: 3` |
| GAP | WALL | 앞에도, 옆에도 장애물이 없음 | `n_clear: 5` |
| WALL | LANE | 양쪽 벽이 없고 노란 차선이 보임 | `n_lane: 5` |
| LANE | WALL | 양쪽 벽이 보임 | `n_walls: 5` |
| 아무 모드 | STOP | 전방 TTC < `ttc_engage_s` (AEB) | `n_aeb_engage: 2` |

### 1-2. 파일 위치와 상태

규칙: 알고리즘은 `core/` 에 **순수 함수**(numpy만, ROS 없음), 노드는 메시지 변환만 한다. 숫자는 코드에 쓰지 않고 `safe.yaml` 에 둔다.

| 파일 | 내용 | 상태 |
| --- | --- | --- |
| [perception/core/scan_utils.py](../../src/perception/perception/core/scan_utils.py) | `normalize_scan`, `crop_fov` | ✅ 완료 (총괄) |
| 〃 | **`cluster_scan`, `find_obstacles`** — 벽/장애물 판정 | 🟡 **라이다 담당** |
| [local_planner/core/gap.py](../../src/local_planner/local_planner/core/gap.py) | **`preprocess`, `safety_bubble`, `disparity_extend`, `find_max_gap`, `best_point`** | 🟡 **라이다 담당** |
| 〃 | `plan_gap` (위 함수 조립 → 목표점, clearance) | ✅ 완료 |
| [local_planner/core/wall.py](../../src/local_planner/local_planner/core/wall.py) | **`wall_distance`, `center_error`** | 🟡 **라이다 담당** |
| 〃 | `front_distance`, `plan_walls` (코너 처리 포함 조립 → 목표점, clearance) | ✅ 완료 |
| [control/core/tracking.py](../../src/control/control/core/tracking.py) | **`PID`** (`steer_mode: pid` 일 때) | 🟡 **라이다 담당** |
| 〃 | `speed_from_front`, `speed_from_steer` | 🟡 컨트롤 담당 |
| 〃 | `pure_pursuit_steer`, `track` (목표점 → 조향각, 속도) | ✅ 완료 |
| [mode_manager/core/observe.py](../../src/mode_manager/mode_manager/core/observe.py) | 스캔 → FSM 판단 재료 (`cluster_scan` 을 부른다) | ✅ 완료 |
| [mode_manager/core/fsm.py](../../src/mode_manager/mode_manager/core/fsm.py), [aeb.py](../../src/mode_manager/mode_manager/core/aeb.py) | 모드 전환, AEB | ✅ 완료 |
| [bringup/config/safe.yaml](../../src/bringup/config/safe.yaml) | 모든 파라미터 (`gap_planner`, `wall_planner`, `gap_follow`, `wall_follow`, `mode_manager`) | 값은 임시. 트랙 실측 후 수정 |

각 함수의 **docstring에 구현 방법이 적혀 있다.** 먼저 읽고 시작한다.

### 1-3. 테스트로 진행 상황 보기

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/local_planner/test/test_gap.py -v           # gap 함수만
python3 -m pytest src/perception/test/test_scan_utils.py -v       # 클러스터링
python3 -m pytest src/local_planner/test/test_wall.py -v          # wall
python3 -m pytest src/control/test/test_tracking.py -v            # PID, 속도 함수
python3 -m pytest                                                 # 전부 (ROS 없이 돈다)
```

`xfailed` = 아직 안 함, `xpassed` = 구현했고 맞음, `failed` = 구현했는데 틀림. **failed를 0으로 만드는 것이 목표다.**

---

## 2. 벽과 장애물 구분하기 (클러스터링)

### 2-1. 생각

맵이 없으므로 "이 점이 벽인가"를 **스캔 한 장의 모양만으로** 정한다.

```text
          ┃ 파이프 벽 (길다, 끊기지 않는다)          ┃
          ┃                                         ┃
          ┃           ▇▇  ← 박스 (짧다, 통로 안)      ┃
          ┃                                         ┃
          ┃                 🚗 →                    ┃
```

1. **클러스터링**: 이웃한 점끼리 거리가 가까우면 같은 물체로 묶는다 → `cluster_scan`
2. **판정**: 묶음이 **짧고**(≤ `max_obstacle_len`) **통로 안**(전방 `d_obs`, 좌우 `corridor_width/2`)에 있으면 장애물, 길면 벽 → `find_obstacles`

> [!IMPORTANT]
> "전방 사각형 안에 점이 있으면 장애물"만으로는 안 된다. **코너에서 정면의 바깥 벽**이 사각형 안에 들어와 장애물로 오인된다. 길이 조건이 이것을 막는다.

### 2-2. 참고: 예전에 만든 obstacle_detector (2026_IFAC)

`/home/myungsub/2026_IFAC/src/obstacle_detector` 는 SLAM 맵 위에서 장애물을 추적하는 C++ 패키지다. 맵·Frenet·칼만 추적은 우리에게 필요 없지만, **클러스터링과 벽 판정 아이디어**는 그대로 가져올 수 있다.

| obstacle_detector | 값 | 우리에게 |
| --- | --- | --- |
| **적응형 breakpoint** (Borges & Aldon): `d_max = r·sin(Δφ) / sin(λ − Δφ) + 3σ` | `lambda_deg: 10`, `cluster_sigma: 0.03` | 우리 `cluster_scan` 의 `break_dist + break_ratio × r` 은 이 식을 거리에 대해 직선으로 근사한 것이다. 먼 곳에서 빔 간격이 넓어지는 것을 반영한다 |
| 너무 작은 묶음 버리기 | `min_cluster_points: 5` | TEA 반사 노이즈 한두 점이 장애물이 되는 것을 막는다. 우리에게는 아직 없는 조건 → 2-3 제안 |
| 장애물 최대 크기 = **AABB 대각선** | `max_obs_size: 0.8` (0.5 m 박스 대각선보다 큼) | 우리 `max_obstacle_len` 은 첫 점~끝 점 거리. 박스의 두 면이 보이는 ㄱ자 모양이면 대각선이 더 정확하다 |
| 끊긴 조각 다시 붙이기 | `cluster_merge_distance: 0.12` | 박스 한 개가 노이즈로 두 조각이 되는 것을 막는다 |
| **벽 판정 = 길이**(주축 길이 ≥ 1.0 m). 선형성(PCA) 조건은 **뺐다** | `wall_min_length_m: 1.0` | 닫힌 고리 트랙 벽은 "길쭉하지" 않아서 선형성 검사에서 떨어졌고, 벽이 장애물로 잡혔다. **"벽 = 길다"가 가장 튼튼한 기준**이라는 교훈 |
| 존재 확인: 최근 5스캔 중 3번 보여야 확정 | `min_hits_confirm` | 우리는 `mode_manager` 의 `n_obstacle: 3` (3프레임 연속)이 같은 역할 |

핵심 코드: `src/obstacle_detector_node.cpp` 858줄 근처 (adaptive-breakpoint clustering), 1030줄 근처 (조각 병합).

### 2-3. 다듬을 것 (제안)

1. **최소 점 개수**: `cluster_scan` 결과에서 점이 `min_cluster_points` 개 미만인 묶음은 장애물 후보에서 뺀다.
2. **박스가 파이프에 붙어 있으면** 둘이 한 묶음(긴 벽)이 되어 장애물을 놓친다. 시뮬 맵에서 박스를 벽에 붙여 보고 확인한다.
   이때 wall follow가 박스를 "튀어나온 벽"으로 보고 피하는지, 아니면 묶음을 꺾이는 점에서 나눠야 하는지(split-and-merge) 정한다.
3. 판정 그림을 남긴다: 실차 bag 스캔 한 장에 벽은 회색, 장애물은 빨강으로 점을 찍은 그림 → Proposal 자료.

> [!NOTE]
> 함수의 인자를 바꾸려면 (예: `lambda_deg`, `min_points` 추가) **먼저 [docs/interfaces.md](../interfaces.md) 를 고치고** 총괄과 얘기한다. `mode_manager` 가 같은 함수를 쓴다.

---

## 3. 플래닝 알고리즘

### 3-1. gap follow (먼저 한다 — 이것만 돼도 완주 백업이 된다)

`plan_gap` 이 아래 순서로 부른다. 그림은 AILAB 교안의 follow the gap과 같다. 마지막 조향은 control 의 `gap_follow` 가 한다.

```text
crop_fov(±90°) → preprocess → safety_bubble → disparity_extend → find_max_gap → best_point → 목표점 → (control) pure pursuit
                  NaN 보간,     가장 가까운 점    거리 차가 큰 경계에서  가장 긴 열린     그 틈에서
                  max_range     주변 반경 0.3 m   차 반폭만큼 가까운     구간            가장 먼 쪽
                  자르기        를 0으로          값으로 덮기
```

- `preprocess` 에서 NaN을 0이 아니라 **보간**한다. 0으로 두면 드롭아웃 한 빔이 틈을 쪼갠다 (interfaces.md "바뀐 것" 표).
- `disparity_extend` 가 차 폭을 반영한다. 이게 없으면 박스 모서리를 스치며 지나간다.

### 3-2. 양쪽 벽 wall follow

수업은 한쪽 벽을 따라갔다. 우리는 **양쪽 벽의 가운데**를 따라간다.

```text
       왼쪽 벽                              e = center_error(d_left, d_right)
        ┃  b ╲ θ                             · 차가 가운데보다 오른쪽이면 e > 0
        ┃      ╲  a                          · 목표점 = 중앙선 위 (lidar_x + L, e). control 이 pure pursuit
        ┃        🚗                            (steer_mode: pid 면 예전처럼 steer = +PID(e), 왼쪽 +)
                                             · 한쪽 벽만 보이면 그 벽에서 half_width 유지
                                             · 코너(한쪽 벽이 사라지고 앞이 막힘)는 plan_walls 가 처리
```

`wall_distance` 는 교안의 두 빔 삼각법(빔 a, b 사이 각 θ, lookahead L)이다. 빔 하나 대신 `beam_window_deg` 폭의 **중앙값**을 쓴다 (TEA 드롭아웃 대비).

### 3-3. 다듬을 것 (제안)

| 문제 | 제안 |
| --- | --- |
| GAP → WALL 로 돌아올 때 조향이 튄다 | `mode_manager` 의 `transition_s`, `max_steer_rate_deg` 로 이미 완화한다. 시뮬에서 확인하고 값만 튜닝 |
| 박스를 지나자마자 WALL로 돌아오면 박스가 옆 벽 거리를 왜곡 | `obstacle_alongside` 영역(`alongside_x_behind/ahead`)을 박스 크기에 맞춘다 |
| 장애물이 연달아 있을 때 GAP ↔ WALL 이 자주 바뀜 | `n_clear` 를 늘리거나, 장애물 구간 전체를 GAP으로 달리는 것과 비교 |
| 속도 | 처음엔 `safe.yaml` 값(0.4~1.0 m/s) 그대로. 3바퀴 완주 후에 `fast.yaml` 에서 올린다 |

---

## 4. 시뮬레이터로 검증하기 (f1sim_ms)

시뮬레이터는 **[f1sim_ms](https://github.com/leemyungsub324/f1sim_ms)** 를 쓴다. f1tenth_gym을 C++ 코어로 바꾼 것이고, **맵 위에 마우스로 박스를 놓는 장애물 생성기**(`tools/obstacle_map_maker.py`)가 들어 있다.
한 레포 안에 gym(ROS 없이)과 ROS 브리지(`f1tenth_gym_ros`)가 둘 다 있다.

두 가지 방법이 있다. **A부터** 한다.

| | A. gym만 (ROS 없음) | B. ROS 브리지 + 우리 launch |
| --- | --- | --- |
| 무엇을 시험 | core 함수 (`plan_gap`/`plan_walls` + `track`) | 노드, 토픽, 모드 전환, AEB까지 전체 |
| 속도 | 빠름. 파라미터 바꿔 반복하기 좋음 | 느림. 실차와 같은 구조 |
| 필요 | `~/f1sim_ms` C++ 코어 빌드 | `~/f1sim_ms` colcon 빌드 + 우리 레포 빌드 |

### 4-0. 설치 (처음 한 번)

```bash
cd ~ && git clone https://github.com/leemyungsub324/f1sim_ms.git       # ~/f1sim_ms 에 받는다
cd ~/f1sim_ms
pip3 install "gym==0.19.0" "pyglet<1.5" pyopengl transforms3d "numpy<2" # 파이썬 의존성 (이미 있으면 그냥 넘어간다)
sudo apt install -y python3-tk ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
     ros-humble-ackermann-msgs ros-humble-xacro ros-humble-robot-state-publisher  # 브리지·장애물 생성기에 필요
python3 setup.py build_ext --inplace                                    # C++ 시뮬 코어 컴파일 (gym/f110_gym/_cpp_backend*.so 생성)
bash -c 'source /opt/ros/humble/setup.bash && colcon build --symlink-install --base-paths f1tenth_gym_ros'  # ROS 브리지 빌드
echo 'export PYTHONPATH=$HOME/f1sim_ms/gym:$PYTHONPATH' >> ~/.bashrc    # 어디서든 f110_gym 을 import 하게 (zsh는 ~/.zshrc)
```

새 터미널을 열고 확인한다. 경로가 `/home/<이름>/f1sim_ms/gym/...` 로 나오면 된다.

```bash
python3 -c "import f110_gym; print(f110_gym.__file__)"
```

> [!WARNING]
> - **레포의 `./install.sh` 는 쓰지 않는다.** 안에서 `pip3 install -e .` 를 하는데, 이게 numpy를 2.x로 올린다. ROS Humble의 `cv_bridge` 는 numpy 1.x로 빌드돼 있어 우리 `lane_detector` 가 깨진다. 위처럼 코어만 제자리 빌드하면 numpy 1.x에서 잘 돈다 (11/19 확인).
> - `gym==0.19.0` 설치가 `error in gym setup command` 로 실패하면 `pip3 install "setuptools<66" "wheel<0.40"` 후 다시 한다.
> - 예전 `~/f1tenth_gym`, `~/f1tenth_ws` 도 `f110_gym`, `f1tenth_gym_ros` 라는 같은 이름을 쓴다. **한 터미널에서 `~/f1tenth_ws/install/setup.bash` 와 섞어 source 하지 않는다.**
>   PYTHONPATH 줄이 있으면 `f110_gym` 은 항상 f1sim_ms 쪽이 잡힌다. 옛 것을 쓰려면 그 줄을 지운다.
> - 예전 `~/f1tenth_gym` 은 ECAD 실습 값 때문에 최고 속도가 0.77 m/s로 묶여 있었다. **f1sim_ms 는 기본 차량 값이라 1 m/s 명령 → 1.00 m/s 로 달린다.** 차량 값은 `~/f1sim_ms/f1tenth_gym_ros/config/sim.yaml` 의 `vehicle:` (설명: `config/vehicle_parameters.md`).

### 4-1. 우리 트랙 비슷한 맵 만들기

맵은 **흑백 그림(png) + 설정(yaml)** 이다. 검정 = 벽, 흰색 = 길. 두 단계로 만든다.

1. **빈 파이프 맵**: 스크립트로 폭 1.2 m 사각 고리 통로를 만든다 (장애물 없음).
2. **박스 놓기**: 장애물 생성기 GUI에서 마우스로 박스를 찍는다 → `pipe_obs.png/.yaml` 로 구워진다.

**① 빈 파이프 맵** — `~/sim/make_pipe_map.py` 로 저장한다.

```python
"""파이프 트랙 비슷한 빈 시뮬레이터 맵(사각 고리 통로)을 만든다. 박스는 obstacle_map_maker 로 놓는다.
    python3 make_pipe_map.py maps/pipe
"""
import sys, pathlib
import numpy as np, cv2

RES = 0.05            # m/px
OUTER = (14.0, 8.0)   # 바깥 벽 가로, 세로 (m)
WIDTH = 1.2           # 통로 폭 (m). 실측값으로 바꾼다

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else 'maps/pipe')
out.parent.mkdir(parents=True, exist_ok=True)
w, h = int(OUTER[0] / RES), int(OUTER[1] / RES)
img = np.zeros((h, w), np.uint8)                       # 0 = 벽(검정)
m = int(WIDTH / RES)
img[1:-1, 1:-1] = 255                                  # 바깥 벽 안쪽은 비움
img[m:-m, m:-m] = 0                                    # 안쪽 섬은 벽
cv2.imwrite(str(out) + '.png', img)
out.with_suffix('.yaml').write_text(
    f"image: {out.name}.png\nresolution: {RES}\norigin: [0.0, 0.0, 0.0]\n"
    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
print('saved', str(out) + '.png', '시작 위치 x=2.0, y=%.2f, theta=0' % (WIDTH / 2))
```

```bash
mkdir -p ~/sim && cd ~/sim                     # 여기에 make_pipe_map.py, sim_check.py 를 저장한다
python3 make_pipe_map.py maps/pipe             # maps/pipe.png, pipe.yaml 생성
```

좌표: 맵 왼쪽 아래가 (0, 0). 아래쪽 직선 구간은 x = 1.2 ~ 12.8, y = 0 ~ 1.2 이고 차는 +x 방향(반시계)으로 돈다.

**② 박스 놓기 (장애물 생성기)**

```bash
export ROS_DOMAIN_ID=2                          # GUI가 띄우는 시뮬레이터도 이 번호를 쓴다
python3 ~/f1sim_ms/tools/obstacle_map_maker.py  # 창이 뜬다
```

| 순서 | 조작 |
| --- | --- |
| 1. 맵 열기 | `찾아보기…` → `~/sim/maps/pipe.yaml` |
| 2. 박스 모양 | `사각형` 선택, 가로x세로 `0.4` `0.4` (실측 박스 크기로) |
| 3. 박스 놓기 | 캔버스 **좌클릭**. 우클릭 = 삭제, `Ctrl+Z` = 되돌리기, 휠 = 줌. 아래 상태줄에 마우스 위치 x, y(m)가 나온다 |
| 4. **시작 포즈** | `시작 포즈` 모드 → (2.0, 0.6) 근처 클릭 후 **오른쪽(+x)으로 드래그**. ⚠️ 안 하면 (0, 0) = 벽 속에서 시작한다 |
| 5. 저장 | 출력 이름(기본 `pipe_obs`) 확인 → `맵만 저장` (A용) 또는 `적용 & 실행` (B, 시뮬레이터까지 바로 뜬다) |

저장하면 `~/sim/maps/` 에 3개가 생긴다: `pipe_obs.png`(박스가 구워진 맵), `pipe_obs.yaml`, `pipe_obs.obstacles.yaml`(박스 위치 기록. 같은 맵을 다시 열면 불러올지 묻는다).
출력 이름을 바꿔 시나리오별로 저장한다.

| 출력 이름 | 박스 배치 (예, 중심 좌표 m) |
| --- | --- |
| `pipe_obs` | 좌우 번갈아: (4.0, 0.35), (7.0, 0.85), (10.0, 0.35) |
| `pipe_obs_row` | 연달아: (5.0, 0.35), (6.0, 0.85) — 1 m 간격 |
| `pipe_obs_wall` | **벽에 붙임**: (6.0, 0.20) — 박스가 아래 벽에 닿게 (2-3의 2번) |

### 4-2. A: 우리 core 함수로 달려 보기

`~/sim/sim_check.py` 로 저장한다. 파라미터는 **실차와 같은 `safe.yaml`** 에서 읽는다. 그래서 시뮬에서 맞춘 값을 그대로 실차에 쓸 수 있다.

```python
"""f1sim_ms(gym)에서 우리 core 함수(계획 plan_gap/plan_walls + 추종 track)를 ROS 없이 돌려 본다.
    python3 sim_check.py gap --render                      # 화면을 보며
    python3 sim_check.py wall --map maps/pipe_obs_wall     # 화면 없이 결과만
"""
import argparse, pathlib, sys
import gym, numpy as np, yaml
from f110_gym.envs import Integrator

REPO = pathlib.Path.home() / '2026AUTOLAB_team2'
sys.path += [str(REPO / 'src/perception'), str(REPO / 'src/local_planner'), str(REPO / 'src/control')]
from local_planner.core.gap import GapParams, plan_gap        # noqa: E402
from local_planner.core.wall import WallParams, plan_walls    # noqa: E402
from control.core.tracking import PID, TrackParams, track     # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('ctrl', choices=['gap', 'wall'])
ap.add_argument('--map', default='maps/pipe_obs', help='확장자 없이')
ap.add_argument('--start', type=float, nargs=3, default=[2.0, 0.6, 0.0], metavar=('X', 'Y', 'THETA'))
ap.add_argument('--laps', type=int, default=3)
ap.add_argument('--render', action='store_true')
args = ap.parse_args()

cfg = yaml.safe_load(open(REPO / 'src/bringup/config/safe.yaml'))   # 실차와 같은 파라미터
def params(cls, node):
    p = cfg[node]['ros__parameters']
    return cls(**{k: p[k] for k in cls.__dataclass_fields__})

if args.ctrl == 'gap':
    plan, pp = plan_gap, params(GapParams, 'gap_planner')      # 계획 (local_planner)
else:
    plan, pp = plan_walls, params(WallParams, 'wall_planner')
tp = params(TrackParams, f'{args.ctrl}_follow')                # 추종 (control)
pid = PID(tp.kp, tp.ki, tp.kd, tp.i_limit)
control = lambda r, a, dt: track(*plan(r, a, pp), pid, dt, tp)

env = gym.make('f110_gym:f110-v0', map=str(pathlib.Path(args.map).resolve()), map_ext='.png',
               num_agents=1, timestep=0.01, integrator=Integrator.RK4,
               lidar_dist=pp.lidar_x)  # LiDAR 를 후륜축 앞 lidar_x 에 둔다. planner 가 같은 값으로 목표점을 옮긴다
obs, _, done, _ = env.reset(np.array([args.start]))
CTRL_EVERY = 5                       # 0.01 s × 5 = 20 Hz, TEA 스캔 주기와 같다
steer = speed = 0.0
for step in range(int(300 / 0.01)):  # 최대 300초
    if step % CTRL_EVERY == 0:
        ranges = obs['scans'][0]
        angles = np.linspace(-4.7 / 2, 4.7 / 2, ranges.size)   # 시뮬 LiDAR 270°, 이미 REP-103
        steer, speed = control(ranges, angles, 0.01 * CTRL_EVERY)
    obs, _, done, _ = env.step(np.array([[steer, speed]]))
    if args.render:
        env.render(mode='human')
    if obs['collisions'][0]:
        print(f'💥 충돌  t={step * 0.01:.1f}s  x={obs["poses_x"][0]:.2f} y={obs["poses_y"][0]:.2f}')
        sys.exit(1)
    if obs['lap_counts'][0] >= args.laps:
        print(f'✅ {args.laps}바퀴 완주  {step * 0.01:.1f}s  (랩당 {step * 0.01 / args.laps:.1f}s)')
        sys.exit(0)
print('⏱ 300초 안에 끝나지 않음 (멈췄거나 제자리)')
sys.exit(2)
```

```bash
cd ~/sim
python3 sim_check.py gap --render                         # 창이 뜨고 차가 달린다. 결과가 터미널에 나온다
python3 sim_check.py gap --map maps/pipe_obs_wall         # 다른 시나리오
python3 sim_check.py wall --render
```

- 함수를 아직 구현하지 않았으면 `NotImplementedError: preprocess: 라이다 담당 구현 필요` 로 바로 멈춘다. 정상이다 (11/19 여기까지 확인).
- `--start` 는 4-1에서 찍은 시작 포즈와 맞춘다. 랩은 시작 지점을 다시 지날 때 센다.
- Ubuntu 화면 녹화(`Print` 키 → 녹화 버튼)로 **Proposal용 영상**을 남긴다.
- 시뮬 LiDAR는 270°, 1080빔, 노이즈가 없다. TEA는 300°, 노이즈와 드롭아웃이 있다. **시뮬 통과 = 실차 통과가 아니다** (AILAB 3주차 Sim-to-Real).

### 4-3. B: ROS로 전체 스택 돌리기

`mode_manager` 의 모드 전환과 AEB까지 보려면 ROS 브리지를 쓴다. 시뮬레이터가 `/scan` (40 Hz)을 내고 `/drive` 를 받으므로 우리 노드를 그대로 붙일 수 있다.
f1sim_ms 의 `obstacle_sim_launch.py` 는 **맵과 시작 위치를 launch 인자로 받는다.** `sim.yaml` 을 고치거나 다시 빌드할 필요가 없다.

**① 터미널 1: 시뮬레이터** (둘 중 하나)

```bash
# (가) 장애물 생성기에서 `적용 & 실행` 버튼 — 4-1 ②의 GUI를 export ROS_DOMAIN_ID=2 한 터미널에서 띄웠으면 이걸로 끝. 로그: /tmp/obstacle_sim_launch.log

# (나) 직접 실행
export ROS_DOMAIN_ID=2                                   # 우리 노드와 같은 번호여야 서로 보인다
source /opt/ros/humble/setup.bash
source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros obstacle_sim_launch.py \
    map_path:=$HOME/sim/maps/pipe_obs map_img_ext:=.png \
    sx:=2.0 sy:=0.6 stheta:=0.0                          # rviz 창이 뜬다. 화면 없이: rviz:=false
```

**② 터미널 2: 우리 스택** (`force_mode` 로 제어기 하나만 시험할 수 있다. AEB는 항상 켜져 있다)

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
./scripts/build.sh --packages-up-to bringup              # 개발 PC는 드라이버 없이 빌드
source install/setup.bash                                # zsh는 setup.zsh
ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP     # GAP | WALL | AUTO
```

**③ 터미널 3: 확인**

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic echo /mode                                    # 지금 모드
ros2 topic hz /scan_filtered                             # 스캔이 오는지 (약 40 Hz)
```

- 차를 처음 자리로 되돌리려면 rviz의 **2D Pose Estimate** 로 클릭·드래그한다 (`/initialpose`).
- 박스 배치를 바꾸려면 GUI에서 고치고 `적용 & 실행` 을 다시 누른다. 떠 있던 시뮬레이터를 끄고 새 맵으로 다시 띄운다. 터미널 2는 그대로 둔다.

> [!WARNING]
> - **11/19 확인한 것**: 시뮬레이터 → `/scan` → `scan_filter` → `/scan_filtered` (40 Hz) → `gap_follow` 까지 연결된다. gap 함수가 stub이라 `gap_follow` 가 `NotImplementedError` 로 죽고, `mode_manager` 가 `STOP: no command from GAP` 을 찍으며 `/drive` 에 0을 낸다. **구현 후 실제로 달리는 것은 아직 못 봤다.** 막힌 곳을 [FULLSTACK.md](../../FULLSTACK.md) 6절에 적어 준다.
> - `profile:=sim` 은 `src/bringup/config/sim.yaml` 을 덮어쓴다. 지금 값은 Levine 복도(폭 약 2 m)용이다. 우리 맵(폭 1.2 m)을 쓰면 `wall_planner.half_width`, `max_wall_dist`, `mode_manager.wall_max_dist` 를 맵에 맞게 고친다.
> - launch 터미널의 `STOP: ...` 로그가 차가 멈춘 이유다 (`no scan` 이면 도메인, `no command from GAP/WALL` 이면 그 노드가 죽었다 → 위로 올려 `NotImplementedError` 나 다른 에러를 찾는다).
> - 브리지는 키보드 조종용 `/cmd_vel` 도 받는다. `teleop_twist_keyboard` 를 같이 켜 두면 우리 `/drive` 와 섞이니 시험할 때는 끈다.

---

## 5. 실차로 옮기기

1. 11/19에 뜬 `bags/static_1`, `pipe_1`, `obstacle_*` 에서 샘플을 뽑아 pytest 데이터로 쓴다.
   ```bash
   export ROS_DOMAIN_ID=2
   cd ~/2026AUTOLAB_team2
   source install/setup.bash
   python3 scripts/extract_samples.py bags/obstacle_1      # data/samples/obstacle_1/scan_0000.npy ...
   python3 scripts/scan_report.py bags/pipe_1              # TEA 주파수, 유효 각도, 잡음
   ```
2. bag을 재생하며 `/mode` 가 박스 앞에서 GAP으로, 지나서 WALL로 바뀌는지 본다 (차를 움직이지 않고 판정만 검증).
3. 실측값으로 `safe.yaml` 을 고친다: 통로 폭 → `half_width`, `max_wall_dist`, `wall_max_dist` / 박스 크기 → `max_obstacle_len` / 차폭 → `corridor_width`, gap `half_width`
4. 바퀴를 띄우고 → 바닥에서 저속(0.4 m/s) → 속도 올리기. 차 옆에 사람이 RB(데드맨)를 잡는다.

---

## ✅ 체크리스트

- [ ] 1절 파이프라인과 각 함수 docstring 읽기
- [ ] `local_planner/core/gap.py` 5개 함수 구현, `test_gap.py` failed 0
- [ ] `~/f1sim_ms` 설치 (4-0), `import f110_gym` 경로 확인
- [ ] 장애물 생성기로 `~/sim/maps` 에 맵 3종 이상 (박스 좌우 번갈아 / 연달아 / 벽에 붙임)
- [ ] `sim_check.py gap` 3바퀴 무충돌, 랩타임 ____ s
- [ ] `cluster_scan`, `find_obstacles` 구현, `test_scan_utils.py` failed 0
- [ ] 실차 bag 스캔에서 코너 벽을 장애물로 오인하지 않음 (판정 그림 저장)
- [ ] `wall.py` 3개 구현, `sim_check.py wall` 3바퀴 무충돌
- [ ] B 방법으로 `force_mode:=AUTO` 에서 WALL ↔ GAP 전환 확인
- [ ] Proposal용: 시뮬 영상 1개, 클러스터링 판정 그림 1장
