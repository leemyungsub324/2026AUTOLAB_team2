# mode_manager

지금 어느 구간인지(LANE, WALL, GAP) 판단해서 그 제어기의 명령을 `/drive` 로 내보내는 패키지다. 위험하면 멈추고(STOP, AEB), 멈춘 채 앞이 계속 막혀 있으면 짧게 후진한다(RECOVER). **차로 나가는 자율주행 명령은 이 노드에서만 나온다.**

조이스틱으로 자율주행을 켜고 끄는 `joy_toggle` 노드도 이 패키지에 있다 (`drivers.launch.py` 가 띄운다).

원칙: 판단할 수 없으면 멈춘다. 스캔이 끊기거나, LiDAR 가 거의 안 보이거나, 고른 제어기의 명령이 끊기거나, 판단 코드에서 예외가 나면 속도 0을 낸다.

## 폴더 구성

```text
mode_manager/
├── mode_manager/
│   ├── mode_manager_node.py   노드: 구독한 값을 core 에 넘기고, 명령이 오면 바로 /drive 발행
│   ├── joy_toggle_node.py     노드: /joy → /teleop, /autonomy. RB 한 번에 자율 ON/OFF
│   └── core/                  알고리즘. 순수 함수, rclpy 없음
│       ├── manager.py         판단 전체 (ModeManager). 속도·조향 제한, 조향 안전 필터
│       ├── fsm.py             LANE ↔ WALL ↔ GAP 전환 규칙 (ModeFSM, 우선순위 GAP > LANE > WALL)
│       ├── observe.py         스캔 → 판단 재료 (Observation)
│       ├── aeb.py             TTC 기반 긴급 제동 (AebLatch), 원호 위 빈 거리
│       ├── recover.py         AEB 교착에서 짧게 후진 (RECOVER)
│       ├── joy_toggle.py      조이스틱 버튼 → 수동/자율 상태
│       └── speed_profile.py   코스 위치별 속도 상한 v(s). 최종 버전 주행에는 안 쓴다 (tools/speed_profile)
└── test/
    ├── mode_manager_test_params.py   테스트용 ManagerParams
    ├── test_duct_exit.py      덕트 출구 판정(/course_remaining), 출구 blending
    └── test_fsm_replay.py     실차 bag 재생 (data/samples/*/fsm_trace.npz)
```

## 입력과 출력

| 구독 | 쓰는 곳 |
| --- | --- |
| `/scan_filtered` | AEB, 모드 판단. **AEB는 실제 LiDAR인 이 토픽만 본다.** 카메라 테이프로 만든 가상 스캔으로는 급정거하지 않는다 |
| `/lane_state` | `valid` 만 본다. LANE 모드 진입 판단 |
| `/odom` (sim 은 `/ego_racecar/odom`) | AEB 와 속도 램프에 쓸 실제 속도 |
| `/course_remaining` | 덕트 끝까지 남은 거리. `planner:=dwa course:=cw\|ccw` 일 때 dwa_planner 가 낸다. 없거나 NaN 이면 출구를 모르는 예전 규칙 |
| `/drive_wall`, `/drive_gap`, `/drive_lane` | 각 제어기의 명령. 최신 것만 저장 |

| 발행 | 내용 |
| --- | --- |
| `/drive` | 고른 명령. 선택된 제어기의 명령이 오면 바로 내고, 끊기면 감시 타이머가 `republish_after_s` 마다 STOP 을 낸다. ackermann_mux 로 간다 |
| `/mode` | 지금 모드 문자열 `LANE`, `WALL`, `GAP`, `STOP`, `RECOVER` |

`joy_toggle` 은 `/joy` 를 받아 `/teleop`(수동 명령, mux 우선)과 `/autonomy`(Bool, true = 자율 ON)를 낸다. 자율이 켜져 있으면 `/teleop` 을 내지 않아서 mux 가 `/drive` 를 통과시킨다.

<details>
<summary>판단 흐름 전체 (파이프라인)</summary>

```text
/scan_filtered ──→ on_scan ──┬─ aeb.py: 유효 빔 비율, 경로 TTC → AEB 작동/해제
                             ├─ recover.py: AEB 가 오래 안 풀리면 후진 계획
                             └─ observe.py → Observation (+ exit_zone: 출구 구간 True/False, 모름 None)
                                  → fsm.py: 근거 카운터(모든 모드, 매 스캔) → 우선순위 중재 → 모드
/lane_state ─────→ on_lane ── lane_valid 저장
/odom ───────────→ on_odom ── 속도 저장
/course_remaining → on_course ── 남은 거리 저장. lane_exit_m 보다 큰 값을 보면 출구 판정 켬 (덕트 입구에서 끔)
/drive_* ────────→ on_command ── 제어기별 (조향, 속도, 받은 시각) 저장
                                  지금 모드의 명령이면 바로 output() 발행
감시 타이머 ──→ 마지막 발행 뒤 republish_after_s 가 지났으면 output() 발행

output():
             멈출 이유가 있나? (스캔 없음, LiDAR 가림, AEB, 예외, 명령 끊김)
               ├ 예 → 후진 중이면 RECOVER 명령, 아니면 속도 0, /mode = STOP
               └ 아니오 → 지금 모드 제어기의 명령
                          → 출구 구간 WALL 이면 LANE 명령을 차선 근거만큼 섞기 (blend_enable)
                          → 조향 한계 자르기, 조향 안전 필터, 모드 전환 직후 조향 변화율 제한
                          → 속도 max_speed·ttc_cap·speed_lead 로 자르기, min_speed·max_accel·max_decel 적용
             → /drive, /mode 발행
```

</details>

<details>
<summary>모드 전환 규칙 (<code>fsm.py</code>)</summary>

우선순위는 GAP > LANE > WALL(기본)이다 (12/8). 아래 모드 → 위 모드는 근거가 N 프레임 연속 차면 넘어가고,
위 모드 → 아래 모드는 그 모드의 WALL 반환 조건으로만 간다. 근거 카운터는 지금 모드와 상관없이 매 스캔 센다.
그래서 GAP 에서 WALL 로 돌아온 그 스캔에 차선 근거가 차 있으면 바로 LANE 이 된다 (차선 구간의 WALL 은 벽이 없으면 곧게 간다).

| 지금 | 다음 | 조건 | 프레임 수 |
| --- | --- | --- | --- |
| WALL | GAP | 전방 통로에 장애물 (LANE 보다 먼저 본다) | `n_obstacle` |
| WALL | LANE | 출구를 알 때: 차선이 보이고 덕트 끝까지 `lane_exit_m` 이하 | `n_lane_zone` |
| WALL | LANE | 출구를 모를 때: 차선이 보이고 양쪽 벽이 없음 | `n_lane` |
| GAP | WALL → LANE | 전방에도 옆에도 장애물이 없음. 그 스캔에 LANE 근거가 차 있으면 바로 LANE | `n_clear` |
| LANE | WALL | 양쪽 벽이 보임 (출구 구간에서 벽이 보일 때 들어왔으면, 벽이 한 번 안 보인 뒤부터 센다) | `n_walls` |
| LANE | WALL | 차선을 잃었고 앞쪽 좌우에 덕트 입구 | `n_lane_lost` |

- LANE → GAP 은 없다. 장애물은 덕트 안에만 있고(1203 bag 의 GAP 11번 모두 덕트 안), 열린 곳의 gap_follow 는 트랙 밖 틈을 고른다.
  차선 구간의 위험은 AEB 와 조향 안전 필터가 맡는다.
- **출구를 아는 경우**는 `planner:=dwa course:=cw|ccw` 로 dwa_planner 가 `/course_remaining` 을 낼 때다. 덕트 위치 표시용 노란 5 cm 테이프가
  차선으로 잡혀 덕트 안에서도 차선이 14~18 % 유효였는데, 출구 밖이면 무시한다. 시뮬은 코스 기억이 안 돼서(SIM_STACK.md) 출구를 모르는 규칙으로 간다.
- 덕트 입구(LANE → WALL)에서 코스 기억이 다시 시작되기 전에는 지난 바퀴의 0 이하 값이 온다. 그래서 `lane_exit_m` 보다 큰 값을 한 번 본 뒤부터 출구 판정에 쓴다.
- **출구 blending** (`blend_enable`): 출구 구간 WALL 에서 차선 근거가 k 번 찼으면 조향을 WALL → LANE 쪽으로 k / `n_lane_zone` 만큼 옮기고,
  속도는 둘 중 작은 쪽을 낸다. 넘어가는 순간 조향이 이어진다. 두 조향이 `blend_agree_deg` 보다 다르면 섞지 않는다.
- 1203_2108·2111 재생 (`test_fsm_replay.py`): 코스 기억이 있는 출구 5번 모두 0.20~0.95 s 빨리 LANE, 덕트 안 오진입 0.

장애물 판단은 perception 의 `cluster_scan`, `find_obstacles` 를 쓴다. `force_mode` 로 모드를 고정하면 전환 없이 AEB 만 동작한다.

</details>

<details>
<summary>AEB, 조향 안전 필터, 속도 램프 (<code>aeb.py</code>, <code>manager.py</code>)</summary>

- 지금 조향으로 갈 원호 위의 TTC(충돌까지 남은 시간)가 `ttc_engage_s` 아래로 `n_aeb_engage` 번 연속 떨어지면 작동한다.
- 작동하면 최소 `aeb_hold_s` 동안 서 있는다. 그 뒤 TTC 가 기준 이상이고 앞이 `aeb_clear_dist` 보다 비어 있는 상태가 `n_aeb_release` 번 연속이면 해제되어 이전 모드로 돌아간다.
  "앞"은 정면 직선 또는 제어기가 원하는 조향에서 가장 가까운 빈 원호 중 긴 쪽이다 (직각 코너처럼 꺾으면 비어 있는 곳).
- **조향 안전 필터** (`steer_guard_s`): 내보내기 직전에, 요청 조향의 원호가 (지금 속도 × `steer_guard_s`) 만큼 비어 있지 않으면
  `steer_guard_step_deg` 간격으로 가장 가까운 빈 조향으로 바꾼다. 어느 쪽도 비어 있지 않으면 요청 그대로 두고 AEB 가 세운다.
  12/3 bag 의 AEB 15번 중 10번이 몇 도 덜 꺾으면 지나갈 수 있었다. 정상 주행에서는 거의 개입하지 않는다 (1725 0 %, 1727 2.7 %).
- **속도 램프** (`speed_lead`): 속도 명령은 실제 속도(odom) + `speed_lead` 를 넘어 앞서가지 않는다. RB 를 누르기 전 차가 서 있는 동안
  명령만 5 m/s 까지 올라가 있다가 누르는 순간 계단으로 들어가던 것(1203_1726)을 막는다.
- **빈 거리 속도 상한** (`ttc_cap_s`, fast 에서만 켬): 지금 조향으로 갈 길의 빈 거리 ÷ `ttc_cap_s` 를 속도 상한으로 둔다. AEB 전에 미리 줄인다.
- **LANE 곡률 속도 상한** (`lane_max_lat_accel`, fast 에서만 켬): LANE 에서 조향이 클수록 옆 가속도가 이 값을 넘지 않는 속도로 줄인다. `lane_max_speed` 와 함께 작은 쪽을 쓴다.
- odom 이 끊기면 제어기의 명령 속도로 TTC 를 계산한다.

</details>

<details>
<summary>RECOVER: AEB 로 선 뒤 짧게 후진 (<code>recover.py</code>)</summary>

차가 멈추면 앞이 `aeb_clear_dist` 보다 가까운 채로 남아 AEB 가 영원히 안 풀릴 수 있다 (12/2 시뮬: 앞 0.58 m 에서 정지).

- `recover_enable: true` 일 때만 한다. `fast.yaml` 과 `sim.yaml` 은 `true`, `safe.yaml` 은 `false` (12/10 에 VESC 후진 확인).
- AEB 가 아니어도 제어기가 0 을 내고 앞이 막혀 갇히면 같은 후진을 한다.
- AEB 가 `recover_after_s` 넘게 안 풀리면 `recover_speed` 로 `recover_dist` 만큼 후진한다. 조향은 앞쪽 좌우 중 빈 쪽의 반대로 최대만큼 꺾는다.
- 차 뒤 상자 안에 점이 보이면 후진하지 않는다. AEB 한 번에 `recover_max_tries` 번 해도 안 풀리면 STOP 으로 남는다.
- 자세한 약속은 [docs/interfaces.md](../../docs/interfaces.md).

</details>

## 띄워 보기

`bringup/launch/stack.launch.py` 가 `force_mode` 인자를 이 노드의 파라미터로 넘긴다.

```bash
export ROS_DOMAIN_ID=2                                             # 2조 도메인
source install/setup.bash                                          # 빌드한 패키지 불러오기
ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO  # 모드 자동 전환
ros2 topic echo /mode                                              # 다른 터미널: 지금 모드 보기
```

STOP 이 나오면 노드 로그에 `STOP: <이유>` 가, 후진 중에는 `RECOVER: ...` 가 1초에 한 번 찍힌다. 주행 중 한 화면으로 보려면 `python3 scripts/live_watch.py`.

## 테스트

모두 구현되어 있고 ROS 없이 돈다.

```bash
python3 -m pytest src/mode_manager     # mode_manager 전체 테스트
```

<details>
<summary>테스트 파일마다 보는 것</summary>

| 파일 | 보는 것 |
| --- | --- |
| `test_manager.py`, `test_fsm.py`, `test_observe.py` | 판단 전체, 모드 전환, 스캔 → 판단 재료 |
| `test_aeb.py`, `test_steer_guard.py` | AEB 작동·해제, 조향 안전 필터 (12/3 실차 스캔) |
| `test_lane_curve_cap.py` | LANE 곡률 속도 상한 |
| `test_recover.py` | 후진 (12/2 시뮬 스캔) |
| `test_joy_toggle.py` | RB 토글, LB 수동, /joy 끊김 |
| `test_publish_on_command.py` | 명령이 오면 바로 발행하는지, AEB 토픽이 `/scan_filtered` 로 고정됐는지 |
| `test_speed_profile.py` | 속도 프로파일 계산 |

</details>
