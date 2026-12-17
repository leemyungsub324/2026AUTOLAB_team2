# control

계획이 낸 경로(목표점)를 **따라가는** 제어기 세 개가 있다. 조향각과 속도는 여기서만 계산한다.
세 제어기는 **항상 동시에** 돌며 각자 명령을 낸다. 그중 무엇을 차로 보낼지는 `mode_manager` 가 고른다. 그래서 제어기는 차를 직접 움직이지 않는다.

| 제어기 | 쓰는 구간 | 입력 (계획) | 출력 |
| --- | --- | --- | --- |
| `wall_follow` | 양쪽에 벽(파이프)이 있는 LiDAR 구간 | `/path_wall` (local_planner/wall_planner) | `/drive_wall` |
| `gap_follow` | 장애물(박스)이 있는 구간 | `/path_gap` (local_planner/gap_planner) | `/drive_gap` |
| `lane_follow` | 노란 테이프 차선 구간 | `/lane_state`, `/lane_waypoints_model` (perception) | `/drive_lane` |

출력은 모두 `ackermann_msgs/AckermannDriveStamped` 이고, 조향각은 왼쪽 + (rad), 속도는 m/s 다.
LANE 속도는 mode_manager 가 곡률에 맞춰 한 번 더 줄인다 (`lane_max_lat_accel`). 목표점이 어디서 오는지는 [local_planner](../local_planner/README.md) 에 있다.

`planner:=dwa` (기본, 최종 버전) 면 launch 가 `wall_follow`, `gap_follow` 의 입력을 둘 다 `/path_dwa` 로 바꾼다. 이때 wall_follow 의 `lost_speed` 는 0 이라, DWA 가 길이 없다고 하면 선다.

## 폴더 구성

```text
control/
├── control/
│   ├── wall_follow_node.py    노드: /path_wall → /drive_wall
│   ├── gap_follow_node.py     노드: /path_gap  → /drive_gap
│   ├── path_follow.py         위 두 노드가 같이 쓰는 노드 클래스. 토픽과 파라미터만 다르다
│   ├── lane_follow_node.py    노드: /lane_state, /lane_waypoints_model → /drive_lane
│   ├── ros_utils.py           make_drive(): (조향, 속도) → 구동 메시지
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── tracking.py        PID, pure pursuit, 속도 규칙 → track (gap, wall)
│       ├── lane_ctrl.py       경로 선택, pure pursuit (lane)
│       ├── drive_stats.py     명령 속도와 odom 비교 (scripts/speed_report.py 가 쓴다. 주행에는 안 씀)
│       └── odom_sign.py       odom 부호가 어디서 뒤집히는지 판정 (scripts/odom_sign_check.py)
└── test/
```

## 파이프라인

```text
/path_wall ─→ wall_follow ─→ /drive_wall ─┐
/path_gap  ─→ gap_follow  ─→ /drive_gap  ─┼→ mode_manager → /drive
/lane_state ───────┬→ lane_follow ─→ /drive_lane ┘
/lane_waypoints_model ┘
```

<details>
<summary>wall_follow, gap_follow 가 하는 일 (<code>core/tracking.py</code> 의 <code>track</code>)</summary>


두 노드는 같은 코드에 파라미터(`safe.yaml` 의 `wall_follow`, `gap_follow` 절)만 다르다. 경로가 올 때마다:

1. `valid=false` 면 조향 0, 속도 `lost_speed`. gap 은 0 (정지), wall 은 느리게 직진하며 mode_manager 판단을 기다린다.
2. 목표점이 후륜축 옆이나 뒤(x <= 0)면 그쪽으로 최대 조향한다. wall 의 코너가 이렇게 온다.
3. 아니면 `steer_mode` 에 따라 조향각을 구한다.
   - `pursuit` (기본): `pure_pursuit_steer`. 후륜축에서 목표점을 지나는 원호 `atan(wheelbase × 2y / (x² + y²))`. 목표점이 `lookahead_max` 보다 멀면 같은 방향으로 당겨 온다.
   - `pid`: 목표점의 y (= wall 의 center_error) 에 `PID`. 예전 wall_follow 방식이다. pursuit 이 말썽이면 yaml 에서 이것으로 되돌린다.
4. 속도 = min(`speed_from_front(clearance)`, `speed_from_steer(조향각)`). 앞이 막혔거나 크게 꺾을수록 느리다.

</details>

<details>
<summary>lane_follow 가 하는 일 (<code>core/lane_ctrl.py</code>)</summary>


`/lane_state` 가 올 때마다:

1. `select_path`: 고전 검출 경로와 모델 경로 중 하나를 고른다. 고전 검출이 심판이다.
   - 고전이 차선을 못 찾으면 경로 없음.
   - 모델 출력이 `model_timeout_s` 안에 왔고 고전과 `max_model_dev_m` 이내로 맞으면 모델 경로, 아니면 고전 경로.
2. `pure_pursuit`: `lookahead_m` 거리의 waypoint 를 향하는 조향각 `atan(wheelbase × 2y / L²)` 를 구한다.
3. 경로를 잠깐 잃으면 `lost_hold_s` 동안 마지막 조향과 `lost_speed` 로 천천히 간다. 그보다 길면 명령을 내지 않고, mode_manager 가 명령이 끊긴 것을 보고 차를 세운다.

</details>

## 노드 하나만 띄워 보기

전체 스택에서 제어기 하나만 차로 보내려면 `force_mode` 를 쓴다. AEB 는 그대로 동작한다.

```bash
export ROS_DOMAIN_ID=2                                             # 2조 도메인
source install/setup.bash                                          # 빌드한 패키지 불러오기
ros2 launch bringup stack.launch.py profile:=sim force_mode:=WALL  # wall_follow 명령만 /drive 로
ros2 topic echo /drive_gap                                         # 다른 터미널: gap_follow 의 명령 보기
```

## 테스트

모두 구현되어 있고 ROS 없이 돈다.

| 테스트 | 보는 것 |
| --- | --- |
| `test_tracking.py` | `PID`(라이다 담당), `speed_from_steer`, `speed_from_front`(하드웨어·컨트롤 담당), `track` |
| `test_lane_ctrl.py` | `pure_pursuit`(카메라 담당), `select_path` |
| `test_drive_stats.py`, `test_odom_sign.py` | bag 분석용 함수 |

```bash
python3 -m pytest src/control     # control 전체 테스트
```
