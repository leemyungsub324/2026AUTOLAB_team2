# mode_manager

지금 어느 구간인지(LANE, WALL, GAP) 판단해서 그 제어기의 명령을 `/drive` 로 내보내는 패키지다. 위험하면 멈춘다(STOP, AEB). **차로 나가는 자율주행 명령은 이 노드에서만 나온다.**

원칙: 판단할 수 없으면 멈춘다. 스캔이 끊기거나, 고른 제어기의 명령이 끊기거나, 판단 코드에서 예외가 나면(아직 stub인 함수 포함) 속도 0을 낸다.

## 폴더 구성

```text
mode_manager/
├── mode_manager/
│   ├── mode_manager_node.py   노드: 구독한 값을 core 에 넘기고, 명령이 오면 바로 /drive 발행
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── manager.py         판단 전체 (ModeManager). 속도·조향 변화율 제한
│       ├── fsm.py             LANE ↔ WALL ↔ GAP 전환 규칙 (ModeFSM)
│       ├── observe.py         스캔 → 판단 재료 (Observation)
│       └── aeb.py             TTC 기반 긴급 제동 (AebLatch)
└── test/
    └── mode_manager_test_params.py   테스트용 ManagerParams
```

## 입력과 출력

| 구독 | 쓰는 곳 |
| --- | --- |
| `/scan_filtered` | AEB, 모드 판단. **AEB는 실제 LiDAR인 이 토픽만 본다.** 카메라 테이프로 만든 `/scan_int` 로는 급정거하지 않는다 |
| `/lane_state` | `valid` 만 본다. LANE 모드 진입 판단 |
| `/odom` (sim 은 `/ego_racecar/odom`) | AEB 에 쓸 실제 속도 |
| `/drive_wall`, `/drive_gap`, `/drive_lane` | 각 제어기의 명령. 최신 것만 저장 |

| 발행 | 내용 |
| --- | --- |
| `/drive` | 고른 명령. 선택된 제어기의 명령이 오면 바로 내고, 끊기면 감시 타이머가 `republish_after_s` 마다 STOP 을 낸다. ackermann_mux 로 간다 |
| `/mode` | 지금 모드 문자열 `LANE`, `WALL`, `GAP`, `STOP` |

## 파이프라인

```text
/scan_filtered ──→ on_scan ──┬─ aeb.py: 유효 빔 비율(n_blind 연속), 경로 위 TTC → AEB 작동/해제
                             └─ observe.py → Observation → fsm.py: 모드 전환
/lane_state ─────→ on_lane ── lane_valid 저장
/odom ───────────→ on_odom ── 속도 저장
/drive_* ────────→ on_command ── 제어기별 (조향, 속도, 받은 시각) 저장
                                  지금 모드의 명령이면 바로 output() 발행
감시 타이머 ──→ 마지막 발행 뒤 republish_after_s 가 지났으면 output() 발행

output():
             멈출 이유가 있나? (스캔 없음, LiDAR 가림, AEB, 예외, 명령 끊김)
               ├ 예 → 속도 0, /mode = STOP
               └ 아니오 → 지금 모드 제어기의 명령
                          → 조향 한계 자르기(좌우 따로), 모드 전환 직후에는 조향 변화율 제한
                          → 속도 max_speed 로 자르기, min_speed·max_accel·max_decel 적용
             → /drive, /mode 발행
```

### 모드 전환 (`fsm.py`)

모든 전환은 같은 조건이 N 프레임 연속일 때만 일어난다. 경계에서 모드가 깜빡이지 않게 하기 위해서다.

| 지금 | 다음 | 조건 | 프레임 수 |
| --- | --- | --- | --- |
| WALL | GAP | 전방 통로에 장애물 | `n_obstacle` |
| WALL | LANE | 차선이 보이고 양쪽 벽이 없음 | `n_lane` |
| GAP | WALL | 전방에도 옆에도 장애물이 없음 | `n_clear` |
| LANE | WALL | 양쪽 벽이 보임 | `n_walls` |
| LANE | GAP | 차선을 잃음 (`lane_valid` 거짓). 위 조건이 먼저다 | `n_lane_lost` |

LANE → GAP 이 없으면 차선을 잃은 뒤 `lane_follow` 가 `lost_hold_s` 후 명령을 끊어 `no command from LANE` STOP 에
갇힌다 (1201_2023 bag 에서 11초). 그래서 `n_lane_lost` 는 `lost_hold_s` 보다 짧아야 하고 `test_config.py` 가 검사한다.

옆 벽 판단(`side_wall_visible`)은 NaN 빔을 빼고 비율을 센다. 검은 덕트는 빔의 절반 이상이 NaN 이다.
창 안의 유효 빔이 `wall_min_valid_ratio` 보다 적으면 판단을 보류하고 벽이 없다고 본다.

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

## 띄워 보기

`bringup/launch/stack.launch.py` 가 `force_mode` 인자를 이 노드의 파라미터로 넘긴다.

```bash
export ROS_DOMAIN_ID=2                                             # 2조 도메인
source install/setup.bash                                          # 빌드한 패키지 불러오기
ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO  # 모드 자동 전환
ros2 topic echo /mode                                              # 다른 터미널: 지금 모드 보기
```

STOP 이 나오면 노드 로그에 `STOP: <이유>` 가 1초에 한 번 찍힌다.

## 테스트

모두 구현되어 있고 ROS 없이 돈다.

```bash
python3 -m pytest src/mode_manager     # mode_manager 전체 테스트
```
