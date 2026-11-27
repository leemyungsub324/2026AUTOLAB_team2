# control

인지 결과로 조향각과 속도를 계산하는 제어기 세 개가 있다. 세 제어기는 **항상 동시에** 돌며 각자 명령을 낸다. 그중 무엇을 차로 보낼지는 `mode_manager` 가 고른다. 그래서 제어기는 차를 직접 움직이지 않는다.

| 제어기 | 쓰는 구간 | 입력 | 출력 |
| --- | --- | --- | --- |
| `gap_follow` | **기본. 전 구간** (차선 구간, 장애물 포함) | `/scan_int` | `/drive_gap` |
| `wall_follow` | `use_wall: true` 일 때만. 장애물 없는 곳 | `/scan_int` | `/drive_wall` |
| `lane_follow` | 백업. `/scan_int` 가 끊겼을 때 (local_grid 가 죽음) | `/lane_state`, `/lane_waypoints_model` | `/drive_lane` |

`/scan_int` 는 local_grid 가 LiDAR 와 카메라 테이프 점을 합친 360° 가상 스캔이다. 노드 코드는 `/scan_filtered` 를 구독하고, `stack.launch.py` 가 `/scan_int` 로 바꿔 연결한다 (remap). 그래서 노드 하나를 `ros2 run` 으로 띄우면 실제 LiDAR 만 본다.

출력은 모두 `ackermann_msgs/AckermannDriveStamped` 이고, 조향각은 왼쪽 + (rad), 속도는 m/s 다.

## 폴더 구성

```text
control/
├── control/
│   ├── wall_follow_node.py    노드: /scan_filtered (launch 가 /scan_int 로 remap) → /drive_wall
│   ├── gap_follow_node.py     노드: /scan_filtered (launch 가 /scan_int 로 remap) → /drive_gap
│   ├── lane_follow_node.py    노드: /lane_state, /lane_waypoints_model → /drive_lane
│   ├── ros_utils.py           make_drive(): (조향, 속도) → 구동 메시지
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── wall.py            벽 거리, 중앙 오차, PID, 속도 표
│       ├── gap.py             Follow the Gap
│       └── lane_ctrl.py       경로 선택, pure pursuit
└── test/
```

## 파이프라인

```text
/scan_int ──────┬→ wall_follow ─→ /drive_wall ─┐
                └→ gap_follow  ─→ /drive_gap  ─┼→ mode_manager → /drive
/lane_state ───────┬→ lane_follow ─→ /drive_lane ┘
/lane_waypoints_model ┘
```

### wall_follow (`core/wall.py` 의 `follow_walls`)

스캔이 올 때마다:

1. `wall_distance` 로 왼쪽·오른쪽 벽까지의 `lookahead` 앞 미래 거리를 구한다.
2. 한쪽 벽만 사라지고 정면 가까이에 벽이 있으면 코너다. 사라진 쪽으로 최대 조향한다.
3. 아니면 `center_error` 로 통로 중앙에서 얼마나 벗어났는지 구하고 (오른쪽이면 +), `PID` 로 조향각을 만든다.
4. `speed_from_steer` 로 조향이 클수록 느린 속도를 고른다.

### gap_follow (`core/gap.py` 의 `follow_gap`)

스캔이 올 때마다:

1. `preprocess`: NaN 을 보간하고, 먼 값을 자르고, 이동평균한다.
2. `safety_bubble`: 가장 가까운 점 주변을 0(막힘)으로 지운다.
3. `disparity_extend`: 거리가 급변하는 모서리를 차 반폭만큼 넓혀 모서리에 부딪히지 않게 한다.
4. `find_max_gap` → `best_point`: 가장 긴 빈 구간 안에서 목표 빔을 고르고, 그 각도로 조향한다.
5. `speed_from_front`: 정면이 가까울수록 느리게 간다.

### lane_follow (`core/lane_ctrl.py`)

`/lane_state` 가 올 때마다:

1. `select_path`: 고전 검출 경로와 모델 경로 중 하나를 고른다. 고전 검출이 심판이다.
   - 고전이 차선을 못 찾으면 경로 없음.
   - 모델 출력이 `model_timeout_s` 안에 왔고 고전과 `max_model_dev_m` 이내로 맞으면 모델 경로, 아니면 고전 경로.
2. `pure_pursuit`: `lookahead_m` 거리의 waypoint 를 향하는 조향각 `atan(wheelbase × 2y / L²)` 를 구한다.
3. 경로를 잠깐 잃으면 `lost_hold_s` 동안 마지막 조향과 `lost_speed` 로 천천히 간다. 그보다 길면 명령을 내지 않고, mode_manager 가 명령이 끊긴 것을 보고 차를 세운다.

## 노드 하나만 띄워 보기

전체 스택에서 제어기 하나만 차로 보내려면 `force_mode` 를 쓴다. AEB 는 그대로 동작한다.

```bash
export ROS_DOMAIN_ID=2                                             # 2조 도메인
source install/setup.bash                                          # 빌드한 패키지 불러오기
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=WALL  # wall_follow 명령만 /drive 로 (시뮬레이터, SIM_STACK.md)
ros2 topic echo /drive_gap                                         # 다른 터미널: gap_follow 의 명령 보기
```

## 담당 함수와 테스트

| 담당 | 함수 | 테스트 |
| --- | --- | --- |
| 라이다 | `gap.preprocess`, `safety_bubble`, `disparity_extend`, `find_max_gap`, `best_point` (먼저) | `test_gap.py` |
| 라이다 | `wall.wall_distance`, `wall.center_error`, `wall.PID` (`use_wall: true` 일 때) | `test_wall.py` |
| 카메라 | `lane_ctrl.pure_pursuit` | `test_lane_ctrl.py` |
| 하드웨어·컨트롤 | `wall.speed_from_steer`, `gap.speed_from_front` | `test_wall.py`, `test_gap.py` |

`follow_walls`, `follow_gap`, `select_path`, `front_distance` 는 구현되어 있다. 조립 함수가 부르는 순서를 보면 내 함수가 어디에 쓰이는지 알 수 있다.

```bash
python3 -m pytest src/control     # control 전체 테스트
```
