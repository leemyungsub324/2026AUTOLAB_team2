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
│       ├── fsm.py             LANE ↔ WALL ↔ GAP 전환 규칙 (ModeFSM)
│       ├── observe.py         스캔 → 판단 재료 (Observation)
│       ├── aeb.py             TTC 기반 긴급 제동 (AebLatch), 원호 위 빈 거리
│       ├── recover.py         AEB 교착에서 짧게 후진 (RECOVER)
│       ├── joy_toggle.py      조이스틱 버튼 → 수동/자율 상태
│       └── speed_profile.py   코스 위치별 속도 상한 v(s). 아직 주행에는 안 쓴다 (tools/speed_profile)
└── test/
    └── mode_manager_test_params.py   테스트용 ManagerParams
```

## 입력과 출력

| 구독 | 쓰는 곳 |
| --- | --- |
| `/scan_filtered` | AEB, 모드 판단. **AEB는 실제 LiDAR인 이 토픽만 본다.** 카메라 테이프로 만든 가상 스캔으로는 급정거하지 않는다 |
| `/lane_state` | `valid` 만 본다. LANE 모드 진입 판단 |
| `/odom` (sim 은 `/ego_racecar/odom`) | AEB 와 속도 램프에 쓸 실제 속도 |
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
                             └─ observe.py → Observation → fsm.py: 모드 전환
/lane_state ─────→ on_lane ── lane_valid 저장
/odom ───────────→ on_odom ── 속도 저장
/drive_* ────────→ on_command ── 제어기별 (조향, 속도, 받은 시각) 저장
                                  지금 모드의 명령이면 바로 output() 발행
감시 타이머 ──→ 마지막 발행 뒤 republish_after_s 가 지났으면 output() 발행

output():
             멈출 이유가 있나? (스캔 없음, LiDAR 가림, AEB, 예외, 명령 끊김)
               ├ 예 → 후진 중이면 RECOVER 명령, 아니면 속도 0, /mode = STOP
               └ 아니오 → 지금 모드 제어기의 명령
                          → 조향 한계 자르기, 조향 안전 필터, 모드 전환 직후 조향 변화율 제한
                          → 속도 max_speed·ttc_cap·speed_lead 로 자르기, min_speed·max_accel·max_decel 적용
             → /drive, /mode 발행
```

</details>

<details>
<summary>모드 전환 규칙 (<code>fsm.py</code>)</summary>

모든 전환은 같은 조건이 N 프레임 연속일 때만 일어난다. 경계에서 모드가 깜빡이지 않게 하기 위해서다.

| 지금 | 다음 | 조건 | 프레임 수 |
| --- | --- | --- | --- |
| WALL | GAP | 전방 통로에 장애물 | `n_obstacle` |
| WALL | LANE | 차선이 보이고 양쪽 벽이 없음 | `n_lane` |
| GAP | WALL | 전방에도 옆에도 장애물이 없음 | `n_clear` |
| LANE | WALL | 양쪽 벽이 보임 | `n_walls` |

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
- odom 이 끊기면 제어기의 명령 속도로 TTC 를 계산한다.

</details>

<details>
<summary>RECOVER: AEB 로 선 뒤 짧게 후진 (<code>recover.py</code>)</summary>

차가 멈추면 앞이 `aeb_clear_dist` 보다 가까운 채로 남아 AEB 가 영원히 안 풀릴 수 있다 (12/2 시뮬: 앞 0.58 m 에서 정지).

- `recover_enable: true` 일 때만 한다. 실차 후진을 확인하기 전까지 `safe.yaml` 은 `false`, `sim.yaml` 은 `true`.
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
| `test_recover.py` | 후진 (12/2 시뮬 스캔) |
| `test_joy_toggle.py` | RB 토글, LB 수동, /joy 끊김 |
| `test_publish_on_command.py` | 명령이 오면 바로 발행하는지, AEB 토픽이 `/scan_filtered` 로 고정됐는지 |
| `test_speed_profile.py` | 속도 프로파일 계산 |

</details>
