# 🧭 11/26 통합 담당 TODO: mode_manager 와 풀스택

> **역할**: 각 파트가 만든 토픽을 받아 `/drive` 하나로 내보내는 `mode_manager` 와, 노드 전체를 띄우는 launch, 풀스택 검증을 맡는다.
> 라이다 담당은 LiDAR 입력(`scan_filter`) → 벽·장애물 클러스터링(`cluster_scan`, `find_obstacles`) → 회피 명령(`gap_follow`)까지 맡는다.
> 통합 담당은 그 결과(클러스터, `/drive_gap`)를 받아 쓰는 쪽이다.

| 맡는 것 | 파일 |
| --- | --- |
| 모드 판단, STOP, 변화율 제한 | [manager.py](../src/mode_manager/mode_manager/core/manager.py) |
| 모드 전환 규칙 | [fsm.py](../src/mode_manager/mode_manager/core/fsm.py) |
| 스캔 → 판단 재료 (라이다 클러스터를 받아 씀) | [observe.py](../src/mode_manager/mode_manager/core/observe.py) |
| AEB | [aeb.py](../src/mode_manager/mode_manager/core/aeb.py) |
| 노드 | [mode_manager_node.py](../src/mode_manager/mode_manager/mode_manager_node.py) |
| 파라미터 | [safe.yaml](../src/bringup/config/safe.yaml) 의 `mode_manager:` 절 |
| launch | [stack.launch.py](../src/bringup/launch/stack.launch.py), [race.launch.py](../src/bringup/launch/race.launch.py) |

## 🚗 차가 움직이려면 꼭 필요한 것

### 시뮬레이터 (지금 막힌 곳)

지금 시뮬레이터에서 차가 서 있는 이유는 세 가지다.

| # | 막힌 곳 | 원인 | 누가 |
| --- | --- | --- | --- |
| A | `mode_manager` 가 계속 `STOP: NotImplementedError: cluster_scan` | `observe()` 가 매 스캔 `cluster_scan` 을 부른다. 예외 → fault → STOP | 라이다 구현 **또는** 통합 1번 |
| B | `gap_follow` 노드가 첫 스캔에 죽는다 → `STOP: no command from GAP` | gap 함수 5개 + `speed_from_front` 가 stub | 라이다, 컨트롤 |
| C | `wall_follow` 노드도 첫 스캔에 죽는다 (traceback) | wall 함수가 stub. `use_wall: false` 라 주행에는 상관없지만 로그가 지저분하다 | 통합 2번 |

B 는 기다리는 수밖에 없다. A 와 C 는 통합 담당이 먼저 풀 수 있다.

### 실차 (시뮬레이터 다음)

| # | 할 일 | 왜 |
| --- | --- | --- |
| D | odom 부호 확인 → AEB 살리기 | 11/24 bag 에서 `/odom` 속도가 − 였다. `aeb.py` 는 속도 ≤ 0 이면 TTC 를 무한대로 봐서 **AEB 가 꺼진다**. 컨트롤 담당 [week13_CONTROL.md](week13_CONTROL.md) 1절과 같이 한다 |
| E | Jetson 에서 `race.launch.py` 풀스택 구동 | 드라이버(`src/external`) + 우리 노드 + 조이스틱 RB. 절차는 [FULLSTACK.md](../FULLSTACK.md) |
| F | 바퀴 띄우고 STOP 경로 전부 확인 | 스캔 끊김, 명령 끊김, `/scan_int` 끊김, AEB. 하나라도 차가 서지 않으면 바닥 주행 금지 |

## 1. GAP 단일 체제에서 `observe` 의 클러스터링 의존 정하기 (A)

`use_wall: false` 의 FSM 은 `grid_alive` 만 본다 ([fsm.py](../src/mode_manager/mode_manager/core/fsm.py) `_rules`).
`obstacle_ahead`, `obstacle_alongside` 는 쓰이지 않는데, 그것을 만들려고 부르는 `cluster_scan` 때문에 차가 선다.

정할 것 (둘 중 하나):

- **(a) 지금처럼 둔다.** 라이다 담당이 `cluster_scan`, `find_obstacles` 를 끝내야 차가 움직인다. 장애물 판단은 나중에 로그(`/mode`)나 GAP 속도 조절에 쓸 수 있다.
- **(b) `use_wall: false` 면 클러스터링을 건너뛴다.** `observe` 가 `grid_alive` 만 채운다. 라이다의 gap 함수만 끝나면 차가 움직인다. 바꾸면 [test_manager.py](../src/mode_manager/test/test_manager.py), [test_observe.py](../src/mode_manager/test/test_observe.py) 를 같이 고친다 (규칙 6).

어느 쪽이든 [docs/interfaces.md](../docs/interfaces.md) 와 [mode_manager/README.md](../src/mode_manager/README.md) 에 결정을 적는다.

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/mode_manager -q      # mode_manager 테스트 전체
```

## 2. 쓰지 않는 `wall_follow` 정리 (C)

`stack.launch.py` 는 `use_wall` 과 상관없이 `wall_follow` 를 띄운다. 둘 중 하나:

- launch 에서 `use_wall: false` 일 때 `wall_follow` 를 띄우지 않는다 (launch 인자 `use_wall` 추가).
- 또는 `wall_follow_node.py`, `gap_follow_node.py` 가 `lane_detector_node.py` 처럼 `NotImplementedError` 를 잡고 경고만 남긴다. 명령을 내지 않으면 `mode_manager` 가 `no command` 로 차를 세우므로 안전하다.

노드 파일은 라이다 담당 core 를 건드리지 않으므로 통합 담당이 고쳐도 된다. 고치기 전에 라이다 담당에게 한마디 한다.

## 3. 시뮬레이터 풀스택 검증

라이다 2번(gap 함수)과 컨트롤 `speed_from_front` 가 들어온 뒤, [SIM_STACK.md](../SIM_STACK.md) "한눈에 보기" 대로 띄운다.

```bash
# 터미널 2 (우리 노드)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.$(basename $SHELL)
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true
```

```bash
# 터미널 3 (확인)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.$(basename $SHELL)
ros2 topic echo /mode --field data          # GAP 이 나와야 한다
ros2 topic hz /drive                        # 스캔 주기(약 20 Hz)로 나와야 한다
```

확인할 것:

- [ ] `/mode` 가 계속 `GAP`. STOP 이 나오면 `mode_manager` 로그의 `STOP: <이유>` 를 본다.
- [ ] `local_grid` 를 Ctrl-C 로 죽이면 약 0.4 초(`grid_timeout_s` 0.25 + 스캔 3장) 뒤 `LANE` (차선 함수가 stub 이면 `no command from LANE` 으로 STOP). 다시 띄우면 0.5 초 뒤 `GAP`.
- [ ] 박스 앞에서 AEB 가 작동해 STOP 했다가, 박스를 치우면 이전 모드로 돌아간다.
- [ ] `safe.yaml` 의 `initial_mode: WALL` 을 `GAP` 으로 바꿔 혼동을 없앤다 (지금은 코드가 몰래 GAP 으로 바꾼다).

## 4. 실차 (D, E, F)

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash
ros2 launch bringup race.launch.py profile:=safe camera_serial:=<시리얼>
```

- odom 부호: 컨트롤 담당이 `scripts/speed_report.py` 로 부호를 보면, VESC 쪽에서 뒤집지 못할 때 `mode_manager` 에 `odom_speed_sign` 파라미터를 추가한다 ([week13_CONTROL.md](week13_CONTROL.md) 1-2절).
- AEB 실측 값: `ttc_margin`(LiDAR → 차 앞끝), `aeb_clear_half_width` 를 줄자로 재서 `safe.yaml` 에 넣는다.
- **AEB 가 실차에서 한 번 작동하는 것을 보기 전까지 RB 는 바퀴를 띄우고만 누른다.**

## 5. 문서

- [ ] [docs/interfaces.md](../docs/interfaces.md) 63행: "차선 구간도 평소에는 … WALL 로 달린다" → GAP 으로 고친다.
- [ ] 1번 결정을 [mode_manager/README.md](../src/mode_manager/README.md) 에 적는다.

## ✅ 체크리스트

- [ ] 1번 결정 (a 또는 b), 테스트 통과
- [ ] 2번 `wall_follow` 정리
- [ ] 시뮬레이터: GAP 주행, LANE 백업 전환, AEB 작동·해제 확인
- [ ] 실차: odom 부호 + 확인 → AEB 작동 확인 (바퀴 띄우고)
- [ ] 실차: `race.launch.py` 로 RB 누른 동안만 주행, 손 떼면 정지
- [ ] 문서 갱신
