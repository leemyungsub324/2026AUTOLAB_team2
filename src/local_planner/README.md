# local_planner

LiDAR 구간의 **계획**을 맡는다. 스캔을 보고 "어디로 갈지"(목표점)와 "앞이 얼마나 비었는지"(clearance)를 정해 `LocalPath` 로 낸다.
조향각과 속도는 정하지 않는다 (예외: fast 의 DWA 는 계획 속도를 clearance 로 바꿔 보낸다. [interfaces.md](../../docs/interfaces.md)). 그건 [control](../control/README.md) 의 `gap_follow`, `wall_follow` 가 한다.

| 노드 | 쓰는 구간 | 입력 | 출력 |
| --- | --- | --- | --- |
| `wall_planner` | 양쪽에 벽(파이프)이 있는 구간 | `/scan_filtered` | `/path_wall` |
| `gap_planner` | 장애물(박스)이 있는 구간 | `/scan_filtered` | `/path_gap` |
| `dwa_planner` | 덕트 구간 전체 (wall, gap 대신) | `/scan_filtered`, `/odom`, `/sensors/imu`, `/mode` | `/path_dwa`, `/dwa_state`, `/course_remaining` (덕트 끝까지 남은 거리 → mode_manager) |

launch 인자 `planner` 가 어느 쪽을 띄울지 정한다.

- `planner:=wall_gap`: `wall_planner` 와 `gap_planner` 가 **항상 동시에** 돈다. 무엇을 차로 보낼지는 `mode_manager` 가 고른다.
- `planner:=dwa` (기본, 12/8): `dwa_planner` 하나만 돈다. `wall_follow`, `gap_follow` 가 모두 `/path_dwa` 를 따른다. `course:=cw|ccw` 를 붙이면 코스 기억을 켠다.

목표점은 후륜축(base_link) 기준이다. x 전방, y 왼쪽 + (m). LiDAR 는 후륜축에서 `lidar_x` 앞에 있으므로 planner 가 옮겨서 낸다.

이름이 `planner` 가 아닌 이유: `MS_SLAM` 브랜치에 전역 경로(raceline)용 `planner` 패키지가 있다. 이 패키지는 맵 없이 스캔에 바로 반응하는 지역(local) 계획이다.

## 폴더 구성

```text
local_planner/
├── local_planner/
│   ├── wall_planner_node.py   노드: /scan_filtered → /path_wall
│   ├── gap_planner_node.py    노드: /scan_filtered → /path_gap
│   ├── dwa_planner_node.py    노드: /scan_filtered, /odom, /sensors/imu, /mode → /path_dwa, /dwa_state, /course_remaining
│   ├── ros_utils.py           make_path(): 계획 결과 → LocalPath 메시지
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── wall.py            벽 거리, 중앙 오차, 코너 판단 → plan_walls
│       ├── gap.py             Follow the Gap → plan_gap
│       ├── dwa.py             조향 후보마다 원호를 그려 충돌·여유를 보는 DWA → select, plan_dwa
│       └── course.py          코스 기억: 덕트를 [길이, 꺾는 각, 폭] 목록으로 기억하고 위치를 민다
└── test/
```

## 파이프라인

```text
planner:=wall_gap
/scan_filtered ─┬→ wall_planner ─ /path_wall ─→ wall_follow ─→ /drive_wall ┐
                └→ gap_planner  ─ /path_gap  ─→ gap_follow  ─→ /drive_gap  ┴→ mode_manager → /drive
                   (local_planner)              (control)

planner:=dwa
/scan_filtered, /odom, /sensors/imu, /mode → dwa_planner ─ /path_dwa ─┬→ wall_follow ─→ /drive_wall ┐
                                                                      └→ gap_follow  ─→ /drive_gap  ┴→ mode_manager
```

<details>
<summary>wall_planner 가 하는 일 (<code>core/wall.py</code> 의 <code>plan_walls</code>)</summary>

스캔이 올 때마다:

1. `wall_distance` 로 왼쪽·오른쪽 벽까지의 `lookahead` 앞 미래 거리를 구한다.
2. 한쪽 벽만 사라지고 정면 가까이에 벽이 있으면 코너다. 사라진 쪽 바로 옆 (x = 0) 을 목표점으로 낸다. control 은 이 점으로 최대 조향한다.
3. 아니면 `center_error` 로 통로 중앙에서 얼마나 벗어났는지 구한다 (오른쪽이면 +). 목표점은 중앙선 위의 `(lidar_x + lookahead, center_error)` 다.
4. 양쪽 벽이 다 없으면 `valid=false`.
5. clearance 는 `front_distance` (정면 중앙값).

</details>

<details>
<summary>gap_planner 가 하는 일 (<code>core/gap.py</code> 의 <code>plan_gap</code>)</summary>

스캔이 올 때마다:

1. `preprocess`: NaN 을 보간하고, 먼 값을 자르고, 이동평균한다.
2. `safety_bubble`: 가장 가까운 점 주변을 0(막힘)으로 지운다.
3. `disparity_extend`: 거리가 급변하는 모서리를 차 반폭만큼 넓혀 모서리에 부딪히지 않게 한다.
4. `find_max_gap` → `best_point`: 가장 긴 빈 구간 안에서 목표 빔을 고른다. 그 빔 위의 점이 목표점이다.
5. 틈이 없으면 `valid=false` (control 이 차를 세운다).
6. clearance 는 정면 ±`front_half_deg` 안의 최솟값.

</details>

### dwa_planner (12/3 추가)

**왜**: 1201_2025 54.8 s 에서 바깥이 움푹 넓어진 오른쪽 코너의 박스 쪽으로 들어가, 오른쪽 최대 조향으로 못 빠져나왔다.
gap 은 가장 깊은 틈을 고를 뿐 그리로 갈 수 있는지는 보지 않는다. DWA 는 조향마다 실제로 갈 길을 그려서 막히지 않는 쪽을 고른다.

<details>
<summary>DWA 가 하는 일 (<code>core/dwa.py</code> 의 <code>select</code>)</summary>

스캔마다:

1. 스캔 → 후륜축 기준 장애물 점. 무효 빔(검은 덕트)은 `unknown_range` 의 벽으로 본다.
2. 조향 후보 `n_steer` 개 (오른쪽 `max_steer_right_deg` ~ 왼쪽 `max_steer_left_deg`, 직진 포함).
3. 후보마다 실제 길을 그린다: 지연 `latency` 동안 지금 조향 → 변화율 `max_steer_rate_deg` → 1단 원호 `commit_dist` → 2단 `n_branch` 갈래로 `horizon` 까지.
4. 몸통(원 여러 개)이 점과 부딪히는지 OpenCV 거리 지도로 본다. 1단이 막히면 버린다. 2단까지 다 막히면 막다른 곳.
5. 점수 = 여유 + 2단까지 막히지 않은 비율 + 끝에서 정면 트인 거리 + 앞으로 간 거리 + goal 쪽으로 간 거리 − 조향 변화.
6. 출력: 고른 원호 위 `target_dist` 의 점 하나. pure pursuit 이 따라가면 고른 조향과 같은 곡률이 된다 (`test_dwa.py`).

</details>

<details>
<summary>코스 기억 (<code>course:=cw|ccw</code>, <code>core/course.py</code>)</summary>

덕트를 "길이, 꺾는 각, 폭" 목록(`config/course_*.yaml` 의 `legs`)으로만 기억한다.

- odom 거리와 자이로로 코스 위 위치를 밀고, 큰 코너는 자이로가 실제로 꺾일 때 넘어가며, 코너 앞에서는 안쪽 벽이 끊기는 곳으로 거리를 고친다.
- 카메라 구간에서 덕트로 들어오는 순간(`/mode` LANE → WALL/GAP) 다시 맞춘다.
- 위치에서 `look` 앞의 코스 가운데 선 점이 DWA 의 goal 이다.
- 파이프가 조금 밀려도 좌표가 아니라 순서와 대략 길이만 쓰므로 다시 잴 필요가 없다.
- `legs` 의 숫자는 주행 bag 의 odom 과 자이로로 쟀다 (cw 12/7, ccw 12/11. 12/15 에 ccw 를 새 ERPM 게인으로 보정).
- `steer_by_memory: false` (`course_ccw.yaml`, 최종 버전) 면 기억은 출구 거리(`/course_remaining`)만 내고 DWA 의 goal 과 속도에는 쓰지 않는다. 시뮬 박스 2개 30번에서 완주 26 → 29, 11.78 → 11.08 s 였다 (`8df5297`).

</details>

<details>
<summary>시뮬 비교 근거 (wall+gap vs DWA vs DWA+코스 기억)</summary>

개인 레포 andong0620/f1tenth_project 브랜치 dwa, `sim/course_sim.py`. ㄷ자 덕트 + 카메라 구간, 파이프 σ 0.1 m 무작위 변형,
박스 2개 무작위, 검은 덕트 빔 손실, odom ±10 %, 오른쪽 13°, 지연 0.25 s, 2바퀴 20번.

| 방법 | 왼쪽 꺾임 방향 | 오른쪽 꺾임 방향 |
| --- | --- | --- |
| wall + gap (이 레포 repackage) | 1/20 | 0/20 |
| dwa | 14/20 | 0/20 |
| dwa + 코스 기억 | 15/20 | 11/20 |

시뮬 코스는 bag 지도에서 손으로 딴 것이라 wall + gap 숫자는 f1sim autolab_track 과 다르다 (거기서는 3바퀴 완주). 같은 조건의 상대 비교로만 본다.
DWA 계열의 실패는 전부 "멈춤"이고 충돌은 0번이었다. 남은 실패는 대부분 코너 바로 앞뒤의 박스다.

</details>

## 띄워 보기

```bash
export ROS_DOMAIN_ID=2                                                     # 2조 도메인
source install/setup.bash                                                  # 빌드한 패키지 불러오기
ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP           # 시뮬: 전체 스택, gap 명령만 /drive 로
ros2 launch bringup race.launch.py planner:=dwa course:=ccw                # 실차: 최종 구성 (fast, 반시계)
ros2 topic echo /path_gap                                                  # 다른 터미널: gap_planner 의 목표점
ros2 topic echo /dwa_state                                                 # 다른 터미널: 고른 조향, 코스 기억 위치
```

## 테스트

모두 구현되어 있고 ROS 없이 돈다.

```bash
python3 -m pytest src/local_planner     # local_planner 전체 테스트
```

| 파일 | 보는 것 |
| --- | --- |
| `test_wall.py`, `test_gap.py` | 라이다 담당 함수. 마지막 `TestFollowWalls`, `TestFollowGap` 은 계획과 추종을 이어서 Lab 3·4 상황을 본다 |
| `test_dwa.py` | 가짜 스캔 + 12/1·12/3 실차 스캔 (`data/samples/`) 에서 DWA 가 멈추지 않고 맞는 쪽으로 트는지 |
| `test_course.py` | 코스 기억의 위치 밀기, 코너 넘기, 재정렬 |
