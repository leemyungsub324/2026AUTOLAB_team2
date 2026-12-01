# mode_manager

어느 제어기(GAP, WALL, LANE)의 명령을 쓸지 골라 `/drive` 로 내보내는 패키지다. 기본은 GAP 하나로 전 구간이고 (`use_wall: false`), LANE 은 `/scan_int` 가 끊겼을 때의 백업이다. 위험하면 멈춘다(STOP, AEB). **차로 나가는 자율주행 명령은 이 노드에서만 나온다.**

원칙: 판단할 수 없으면 멈춘다. 스캔이 끊기거나, 고른 제어기의 명령이 끊기거나, 판단 코드에서 예외가 나면(아직 stub인 함수 포함) 속도 0을 낸다.
예외는 차선 감시 하나다. 감시는 속도 상한만 낮추고, 판단할 수 없으면 아무것도 하지 않는다. STOP 을 내지 않는다.

## 폴더 구성

```text
mode_manager/
├── mode_manager/
│   ├── mode_manager_node.py   노드: 구독한 값을 core 에 넘기고, 명령이 오면 바로 /drive 발행
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── manager.py         판단 전체 (ModeManager). 속도·조향 변화율 제한
│       ├── fsm.py             WALL ↔ GAP, /scan_int 끊기면 LANE (ModeFSM)
│       ├── observe.py         스캔 → 판단 재료 (Observation)
│       ├── aeb.py             TTC 기반 긴급 제동 (AebLatch)
│       └── lane_monitor.py    차선 감시: /scan_int 통로 가운데 vs 모델 차선 가운데 (MonitorLatch)
└── test/
    └── mode_manager_test_params.py   테스트용 ManagerParams
```

## 입력과 출력

| 구독 | 쓰는 곳 |
| --- | --- |
| `/scan_filtered` | AEB, 모드 판단. **AEB는 실제 LiDAR인 이 토픽만 본다.** 카메라 테이프로 만든 `/scan_int` 로는 급정거하지 않는다 |
| `/scan_int` | 도착 시각: 끊기면 LANE 백업. 내용: 차선 감시에만 쓴다 (`monitor_enable` 일 때) |
| `/lane_waypoints_model` | 차선 감시 (`monitor_enable` 일 때만 구독). `valid` 가 false 면 버린다 |
| `/odom` (sim 은 `/ego_racecar/odom`) | AEB 에 쓸 실제 속도 |
| `/drive_wall`, `/drive_gap`, `/drive_lane` | 각 제어기의 명령. 최신 것만 저장 |

| 발행 | 내용 |
| --- | --- |
| `/drive` | 고른 명령. 선택된 제어기의 명령이 오면 바로 내고, 끊기면 감시 타이머가 `republish_after_s` 마다 STOP 을 낸다. ackermann_mux 로 간다 |
| `/mode` | 지금 모드 문자열 `LANE`, `WALL`, `GAP`, `STOP`. 차선 감시는 이 값을 바꾸지 않는다 |
| `/lane_dev` | 차선 감시 편차 (m, std_msgs/Float32). NaN = 판단 불가. `monitor_enable` 일 때만 |

차선 감시를 켜면 TF `base_link → laser` 도 읽는다 (local_grid 처럼 올 때까지 다시 시도한다).

## 파이프라인

```text
/scan_filtered ──→ on_scan ──┬─ aeb.py: 유효 빔 비율(n_blind 연속), 경로 위 TTC → AEB 작동/해제
                             └─ observe.py → Observation → fsm.py: 모드 전환
/scan_int ───────→ on_grid ── 도착 시각 저장 (grid_alive)
                             └─ monitor_enable: lane_monitor.py → 편차 → MonitorLatch → capped, /lane_dev
/lane_waypoints_model → on_lane_model ── 모델 경로와 받은 시각 저장
/odom ───────────→ on_odom ── 속도 저장
/drive_* ────────→ on_command ── 제어기별 (조향, 속도, 받은 시각) 저장
                                  지금 모드의 명령이면 바로 output() 발행
감시 타이머 ──→ 마지막 발행 뒤 republish_after_s 가 지났으면 output() 발행

output():
             멈출 이유가 있나? (스캔 없음, LiDAR 가림, AEB, 예외, 명령 끊김)
               ├ 예 → 속도 0, /mode = STOP
               └ 아니오 → 지금 모드 제어기의 명령
                          → 조향 한계 자르기(좌우 따로), 모드 전환 직후에는 조향 변화율 제한
                          → 속도 max_speed 로 자르기 → capped 면 monitor_speed_cap 으로 자르기
                          → min_speed·max_accel·max_decel 적용
             → /drive, /mode 발행
```

### 모드 전환 (`fsm.py`)

모든 전환은 같은 조건이 N 프레임 연속일 때만 일어난다. 경계에서 모드가 깜빡이지 않게 하기 위해서다.

| 지금 | 다음 | 조건 | 프레임 수 |
| --- | --- | --- | --- |
| WALL | GAP | 전방 통로에 장애물 (실제 LiDAR) | `n_obstacle` |
| GAP | WALL | 전방에도 옆에도 장애물이 없음 | `n_clear` |
| WALL, GAP | LANE (백업) | `/scan_int` 가 `grid_timeout_s` 넘게 안 옴 (local_grid 가 죽음) | `n_grid_lost` |
| LANE | WALL | `/scan_int` 가 다시 옴 | `n_grid_back` |

`use_wall: false` (기본, 11/26 결정) 이면 WALL 을 쓰지 않는다. GAP 하나로 전 구간을 달리고, `/scan_int` 가 끊기면 LANE 백업, 돌아오면 GAP 이다.
`force_mode:=WALL` 로 고정해서 시험하는 것은 그대로 된다. local_grid 가 카메라 테이프를 `/scan_int` 의 벽으로 바꿔 주므로 차선 구간도 GAP 으로 달린다.

장애물 판단은 perception 의 `cluster_scan`, `find_obstacles` 를 쓴다. 이 두 함수가 stub 이면 판단 중 예외가 나서 `force_mode:=AUTO` 에서는 차가 멈춘다. 그때는 `force_mode` 로 모드를 고정해 시험한다.

### AEB (`aeb.py`)

- **지금 조향으로 달릴 경로 위의 점**만 보고 TTC(충돌까지 남은 시간)를 구한다(`path_ttc`). 경로는 마지막으로 낸
  조향의 원호이고 폭은 `2 × aeb_clear_half_width` 이다. 예전에는 ±30° 콘 안의 모든 빔을 봐서, 회전 중 콘 가장자리의
  옆 벽에도 작동했다.
- 그 TTC 가 `ttc_engage_s` 아래로 `n_aeb_engage` 번 연속 떨어지면 작동한다.
- 작동하면 최소 `aeb_hold_s` 동안 서 있는다. 그 뒤 TTC 가 기준 이상이고 앞이 `aeb_clear_dist` 보다 비어 있는 상태가 `n_aeb_release` 번 연속이면 해제되어 이전 모드로 돌아간다.
- odom 이 끊기면 제어기의 명령 속도로 TTC 를 계산한다.
- `force_mode` 로 모드를 고정해도 AEB 는 동작한다.
- LiDAR blind: `ttc_fov_deg` 안에서 좌우 `blind_fill_deg` 안에 유효 빔이 있는 빔의 비율이 `min_valid_ratio` 아래로
  `n_blind` 번 연속이면 멈춘다. 덕트 앞의 순간 결측으로는 서지 않는다.

### 조향 한계

왼쪽은 `max_steer_deg`, 오른쪽은 `max_steer_right_deg` 로 자른다. 지금 서보 설정(`servo_max` 0.85)으로는 오른쪽이
−13.1° 에서 잘리기 때문이다. 서보가 더 돌 수 있으면 `vesc.yaml` 의 `servo_max` 와 이 값을 같이 올린다.

### 차선 감시 (`lane_monitor.py`)

`/scan_int` 로 본 통로 가운데와 학습 모델이 본 차선 가운데가 계속 어긋나면 속도 상한만 낮춘다. 자세한 것은 [docs/lane_monitor.md](../../docs/lane_monitor.md).

| 파라미터 | 시작값 | 뜻 |
| --- | --- | --- |
| `monitor_enable` | false | launch 인자 `monitor:=true` 로 켠다 |
| `monitor_xs_m` | 1.0~2.5, 0.25 간격 | 비교할 x (후륜축 기준, 모델 waypoint 거리와 같게) |
| `monitor_band_m` | 0.10 | 각 x 에서 ±이 범위의 점만 본다 |
| `monitor_min_width_m`, `monitor_max_width_m` | 0.8, 1.6 | 통로 폭이 이 밖이면 그 x 는 버린다 |
| `monitor_min_valid` | 3 | 비교한 x 가 이보다 적으면 NaN |
| `monitor_dev_m` / `n_monitor_bad` | 0.20 / 5 | 편차가 이보다 큰 프레임이 연속 n 번 → 상한 |
| `monitor_release_m` / `n_monitor_good` | 0.12 / 10 | 상한 중 이 이하가 연속 n 번 → 해제 |
| `monitor_max_age_s` | 0.2 | 모델 출력이 이보다 오래되면 비교하지 않는다 (받은 시각 기준) |
| `monitor_nan_release_s` | 1.0 | 판단 불가가 이만큼 이어지면 상한을 푼다 |
| `monitor_speed_cap` | 0.5 m/s | 상한 중 속도 |

- 장애물 회피 중(`obstacle_ahead`, `obstacle_alongside`)에는 카운터를 멈춘다. 그래서 `force_mode` 로 고정해도 감시가 켜져 있으면 `observe` 를 돌린다 (예외가 나도 차는 서지 않는다).
- 상한이 걸리면 로그에 `CAP: lane_dev 0.31 m > 0.20 m` 가 1초에 한 번 찍힌다.

## 띄워 보기

`bringup/launch/stack.launch.py` 가 `force_mode` 인자를 이 노드의 파라미터로 넘긴다.

```bash
export ROS_DOMAIN_ID=2                                             # 2조 도메인
source install/setup.bash                                          # 빌드한 패키지 불러오기
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO  # 모드 자동 전환 (시뮬레이터, SIM_STACK.md)
ros2 topic echo /mode                                              # 다른 터미널: 지금 모드 보기
```

차선 감시까지 켜려면 `monitor:=true` 를 붙인다. 모델 폴더(`models/current`)가 없으면 lane_model 만 죽고 감시는 NaN 이다.

```bash
export ROS_DOMAIN_ID=2
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP mount_tf:=true monitor:=true
ros2 topic echo /lane_dev                                          # 다른 터미널: 편차 (m)
```

STOP 이 나오면 노드 로그에 `STOP: <이유>` 가 1초에 한 번 찍힌다.

## 테스트

모두 구현되어 있고 ROS 없이 돈다.

```bash
python3 -m pytest src/mode_manager     # mode_manager 전체 테스트
```
