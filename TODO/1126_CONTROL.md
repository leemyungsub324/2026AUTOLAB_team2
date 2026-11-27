# 🕹️ 11/26 하드웨어·컨트롤 담당 TODO: 속도 함수 두 개

> **상황 (11/26)**: 시연 트랙 시뮬레이터와 우리 스택이 연결됐다 ([SIM_STACK.md](../SIM_STACK.md)).
> 차가 움직이려면 라이다 담당의 gap 함수와 함께 아래 속도 함수가 필요하다. 지금은 GAP 하나로 전 구간을 달린다 (`use_wall: false`).
> 실차 작업(odom 부호, 속도 게인, 스톨, 직진)은 그대로 [week13_CONTROL.md](week13_CONTROL.md) 를 따른다.

| 순서 | 파일 | 함수 | 왜 필요한가 |
| --- | --- | --- | --- |
| 1 | [gap.py](../src/control/control/core/gap.py#L117) | `speed_from_front` | GAP 모드의 속도. 비어 있으면 `gap_follow` 가 죽는다 |
| 2 (나중) | [wall.py](../src/control/control/core/wall.py#L126) | `speed_from_steer` | `use_wall: true` 로 바꿀 때만 쓴다 |

구현 방법은 각 함수의 docstring에 있다. 둘 다 `np.interp` 나 `if` 몇 줄이면 된다. 자세한 설명은 [week12_MOTOR_CONTROL.md](week12_MOTOR_CONTROL.md) 7-1절.

## 1. 테스트로 확인

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/control/test/test_gap.py -q -k speed    # speed_from_front
python3 -m pytest src/control/test/test_wall.py -q -k speed   # speed_from_steer
```

xfailed가 xpassed로 바뀌면 맞은 것이다.

## 2. 시뮬레이터에서 속도 값 보기

라이다 담당의 gap 함수까지 들어가면 시뮬레이터에서 속도를 볼 수 있다 ([SIM_STACK.md](../SIM_STACK.md) 3절).

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.$(basename $SHELL)
ros2 topic echo /drive --field drive.speed                         # 우리가 보낸 속도 명령
ros2 topic echo /ego_racecar/odom --field twist.twist.linear.x     # 시뮬 차의 실제 속도
```

- 직선에서 `max_speed`, 장애물·코너 앞에서 `min_speed` 쪽으로 내려가는지 본다.
- 시뮬레이터는 모터 스톨이 없다. `min_speed` 는 실차 시험(week13 3절)에서 정한다.

## ✅ 체크리스트

- [ ] `speed_from_front` 테스트 통과
- [ ] 시뮬레이터에서 앞이 막히면 속도가 내려가는 것 확인
- [ ] (나중) `speed_from_steer` 테스트 통과
