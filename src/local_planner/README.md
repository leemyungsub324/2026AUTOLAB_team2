# local_planner

LiDAR 구간의 **계획**을 맡는다. 스캔을 보고 "어디로 갈지"(목표점)와 "앞이 얼마나 비었는지"(clearance)를 정해 `LocalPath` 로 낸다.
조향각과 속도는 정하지 않는다. 그건 [control](../control/README.md) 의 `gap_follow`, `wall_follow` 가 한다.

| 노드 | 쓰는 구간 | 입력 | 출력 |
| --- | --- | --- | --- |
| `wall_planner` | 양쪽에 벽(파이프)이 있는 구간 | `/scan_filtered` | `/path_wall` |
| `gap_planner` | 장애물(박스)이 있는 구간 | `/scan_filtered` | `/path_gap` |

두 노드는 **항상 동시에** 돈다. 무엇을 차로 보낼지는 `mode_manager` 가 고른다.

목표점은 후륜축(base_link) 기준이다. x 전방, y 왼쪽 + (m). LiDAR 는 후륜축에서 `lidar_x` 앞에 있으므로 planner 가 옮겨서 낸다.

이름이 `planner` 가 아닌 이유: `MS_SLAM` 브랜치에 전역 경로(raceline)용 `planner` 패키지가 있다. 이 패키지는 맵 없이 스캔에 바로 반응하는 지역(local) 계획이다.

## 폴더 구성

```text
local_planner/
├── local_planner/
│   ├── wall_planner_node.py   노드: /scan_filtered → /path_wall
│   ├── gap_planner_node.py    노드: /scan_filtered → /path_gap
│   ├── ros_utils.py           make_path(): 계획 결과 → LocalPath 메시지
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── wall.py            벽 거리, 중앙 오차, 코너 판단 → plan_walls
│       └── gap.py             Follow the Gap → plan_gap
└── test/
```

## 파이프라인

```text
/scan_filtered ─┬→ wall_planner ─ /path_wall ─→ wall_follow ─→ /drive_wall ┐
                └→ gap_planner  ─ /path_gap  ─→ gap_follow  ─→ /drive_gap  ┴→ mode_manager → /drive
                   (local_planner)              (control)
```

### wall_planner (`core/wall.py` 의 `plan_walls`)

스캔이 올 때마다:

1. `wall_distance` 로 왼쪽·오른쪽 벽까지의 `lookahead` 앞 미래 거리를 구한다.
2. 한쪽 벽만 사라지고 정면 가까이에 벽이 있으면 코너다. 사라진 쪽 바로 옆 (x = 0) 을 목표점으로 낸다. control 은 이 점으로 최대 조향한다.
3. 아니면 `center_error` 로 통로 중앙에서 얼마나 벗어났는지 구한다 (오른쪽이면 +). 목표점은 중앙선 위의 `(lidar_x + lookahead, center_error)` 다.
4. 양쪽 벽이 다 없으면 `valid=false`.
5. clearance 는 `front_distance` (정면 중앙값).

### gap_planner (`core/gap.py` 의 `plan_gap`)

스캔이 올 때마다:

1. `preprocess`: NaN 을 보간하고, 먼 값을 자르고, 이동평균한다.
2. `safety_bubble`: 가장 가까운 점 주변을 0(막힘)으로 지운다.
3. `disparity_extend`: 거리가 급변하는 모서리를 차 반폭만큼 넓혀 모서리에 부딪히지 않게 한다.
4. `find_max_gap` → `best_point`: 가장 긴 빈 구간 안에서 목표 빔을 고른다. 그 빔 위의 점이 목표점이다.
5. 틈이 없으면 `valid=false` (control 이 차를 세운다).
6. clearance 는 정면 ±`front_half_deg` 안의 최솟값.

## 노드 하나만 띄워 보기

```bash
export ROS_DOMAIN_ID=2                                             # 2조 도메인
source install/setup.bash                                          # 빌드한 패키지 불러오기
ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP   # 전체 스택, gap 명령만 /drive 로
ros2 topic echo /path_gap                                          # 다른 터미널: gap_planner 의 목표점 보기
```

## 담당 함수와 테스트

| 담당 | 함수 | 테스트 |
| --- | --- | --- |
| 라이다 | `wall.wall_distance`, `wall.center_error` | `test_wall.py` |
| 라이다 | `gap.preprocess`, `safety_bubble`, `disparity_extend`, `find_max_gap`, `best_point` | `test_gap.py` |

`plan_walls`, `plan_gap`, `front_distance` 는 구현되어 있다.
`test_wall.py`, `test_gap.py` 의 마지막 `TestFollowWalls`, `TestFollowGap` 은 계획과 control 의 추종을 이어서 Lab 3·4 상황을 본다.

```bash
python3 -m pytest src/local_planner     # local_planner 전체 테스트
```
