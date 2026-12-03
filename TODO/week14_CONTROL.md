# 🕹️ 14주차 컨트롤 담당 TODO: 조향 센터·좌우 범위 → 속도 추종 → VESC 후진 확인

> 기간 12/7~12/13. 12/17 최종 시연(3바퀴 × 2회) 전 마지막 개발 주간이다. **랩타임용 속도 올리기는 3바퀴 완주 뒤에** 한다.
> 완료 기준은 모든 파트가 같다: **실차 bag 으로 확인 + 기록 표에 한 줄.** (컨트롤은 시뮬보다 실차가 기준이다.)
>
> 담당 파일: `src/bringup/config/motor_3300.yaml`, `src/bringup/config/vesc.yaml`, `safe.yaml` 의 `max_steer_deg`·`wheelbase`·`min_speed`·`max_accel`·`max_decel`, `control/core/drive_stats.py`, `scripts/speed_report.py`.
> 13주차 절차와 기록은 [week13_CONTROL.md](week13_CONTROL.md) 에 있다. 이 문서는 그 다음이다.

| 날짜 | 할 것 |
| --- | --- |
| 12/7 | 1절 조향 센터와 좌우 범위 (바퀴 띄움 → 바닥) |
| 12/8 | 3절 VESC 후진 확인 (총괄과 같이) |
| 12/9 (중간) | 1절·3절 결과 공유. `max_steer_deg` 확정 |
| 12/9~11 | 2절 속도 추종·가감속, 4절 13주차 남은 것 |
| 12/12~13 | 리허설 bag 으로 명령 vs odom 비교, 5절 (완주 뒤) 속도 올리기 |

---

## 0. 값이 어디에 있는가 (먼저 읽기)

**우리 풀스택(`race.launch.py`)은 우리 레포의 설정만 읽는다.** `~/f1tenth_ws` 의 `vesc.yaml` 은 `f110` 명령(f1tenth 기본 스택)만 쓰고, 시연 때 띄우는 `race` 에는 들어가지 않는다 ([FULLSTACK.md](../FULLSTACK.md)).
그래서 조향 센터와 게인은 아래 파일에서 고친다. 고친 뒤 `./scripts/build.sh` 는 필요 없다 (`--symlink-install`). launch 만 다시 띄운다.

| 파일 | 값 | 지금 | 뜻 |
| --- | --- | --- | --- |
| [motor_3300.yaml](../src/bringup/config/motor_3300.yaml) | `steering_angle_to_servo_offset` | 0.5728 | 조향 0 일 때의 서보 값 (센터) |
| 〃 | `steering_angle_to_servo_gain` | −1.2135 | 서보 = 게인 × 조향각(rad) + 오프셋. − 면 왼쪽(+)이 서보 값 감소 |
| 〃 | `speed_to_erpm_gain` | 3600 (odom 노드는 −3600) | 12/1 4.8 m 시험으로 맞춘 값 |
| [vesc.yaml](../src/bringup/config/vesc.yaml) | `servo_min`, `servo_max` | 0.15, 0.85 | 서보 값 상한. 링크가 끝에 걸려 서보가 타지 않게 |
| 〃 | `vesc_to_odom_node.wheelbase` | 0.323 | 축간 거리 |
| [safe.yaml](../src/bringup/config/safe.yaml) | `max_steer_deg` (wall_follow, gap_follow, lane_follow, mode_manager) | 20 | 제어기가 내는 조향 상한. **모두 같은 값** |
| 〃 | `wheelbase` (wall/gap/lane_follow, **mode_manager**) | 0.323 | mode_manager 는 이제 AEB 경로 계산에도 쓴다. 다르면 `test_config.py` 가 잡는다 |
| 〃 | `mode_manager.min_speed`, `max_accel`, `max_decel` | 0.3, 1.5, 3.0 | 속도 하한, 가감속 상한 |

---

## 1. 조향 센터와 좌우 범위 (12/7, 가장 먼저)

### 1-1. 지금 문제: 오른쪽 조향이 13° 에서 잘린다

11/30 받침대 시험([week13 4-3](week13_CONTROL.md#4-3-최대-조향각))을 지금 값으로 계산하면 이렇다.

| 명령 | 서보 = −1.2135 × δ + 0.5728 | `servo_min/max` 로 자른 값 | 실제로 낼 수 있는 조향 |
| --- | --- | --- | --- |
| 왼쪽 20° (+0.349 rad) | 0.149 | 0.15 | 왼쪽 약 20° |
| 오른쪽 20° (−0.349 rad) | 0.996 | **0.85** | **오른쪽 약 13.1°** |

**오프셋(직진 서보 값 0.5728)이 서보 범위 [0.15, 0.85] 의 가운데(0.50)에서 0.07 벗어나 있어서**, 오른쪽으로는 범위가 일찍 끝난다.
제어기와 AEB 는 좌우 모두 20° 를 낼 수 있다고 믿는다. 오른쪽 꺾임(오른쪽 통로 진입, 후진 회복)에서 생각보다 덜 꺾인다.

### 1-2. 고치는 순서

1. **기계 센터 맞추기 (바퀴 띄움)**: 서보 혼을 빼고 서보에 0.50 을 준 상태에서 바퀴가 정면을 보도록 혼·링크를 다시 끼운다. 그러면 오프셋이 0.5 근처가 되고, 좌우 범위가 대칭이 된다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 10 /commands/servo/position std_msgs/msg/Float64 "{data: 0.50}"   # 드라이버(race 또는 drivers launch)가 떠 있어야 한다
```

2. **좌우 끝 확인 (바퀴 띄움)**: 서보 값을 0.50 에서 0.02씩 바꿔 가며 좌우로 링크가 끝에 닿기 직전 값을 찾는다. **"지잉" 소리가 나면 바로 되돌린다.** 그 값에 0.02 여유를 두고 `servo_min`, `servo_max` 로 한다.
3. **직진 오프셋 미세 조정 (바닥)**: [week13 4-2](week13_CONTROL.md#4-2-48-m-직진-바닥-타일-줄눈-따라) 4.8 m 직진. 편차 10 cm 이내가 될 때까지 오프셋을 0.005씩.
4. **실제 최대 조향각 (바닥)**: 좌우 최대 명령으로 한 바퀴 원을 돌고 지름 D 를 잰다. 조향각 = atan(축간 0.323 ÷ (D/2)). 왼쪽·오른쪽 따로.
5. **게인 다시 맞추기**: 4 의 실제 각도로 `steering_angle_to_servo_gain` 을 고친다 (서보 변화량 ÷ 각도 변화량). 좌우가 다르면 작은 쪽을 기준으로 `max_steer_deg` 를 정한다.
6. **`max_steer_deg` 반영**: 좌우 중 작은 실제 각도(여유 1° 빼고)를 `safe.yaml` 의 네 곳에 같은 값으로. 총괄에게 알린다 (mode_manager 의 AEB 경로와 RECOVER 가 이 값을 쓴다).

| 단계 | 값 | 결과 |
| --- | --- | --- |
| 혼 다시 끼운 뒤 직진 서보 값 | ____ | |
| `servo_min` / `servo_max` | ____ / ____ | |
| 4.8 m 직진 편차 (오프셋) | ____ cm (____) | 10 cm 이내 |
| 원 지름 왼쪽 / 오른쪽 | ____ m / ____ m | |
| 실제 최대 조향 왼쪽 / 오른쪽 | ____ ° / ____ ° | |
| 게인, `max_steer_deg` | ____, ____ | |

> [!WARNING]
> 혼을 다시 끼우면 지금까지의 오프셋·게인 측정이 모두 바뀐다. 시간이 없으면 1 을 건너뛰고, 2~6 만 해서 **좌우 중 작은 각도로 `max_steer_deg` 를 낮추는 것**만이라도 한다.

---

## 2. 속도 추종과 가감속: 명령 vs odom (12/9~11)

### 2-1. 지금까지

12/1 4.8 m 시험(게인 3600, 0.8 m/s 두 번): 실제 속도 오차 −1~−2%, 추종 비율 1.006~1.007. **0.8 m/s 하나는 맞았다.** 나머지 속도와 가감속은 아직이다.

### 2-2. 일정 속도 (week13 2-1 방법 그대로)

0.4 / 0.6 / 1.0 / 1.2 / 1.5 m/s 를 4.8 m 구간에서. 기록은 [week13 2-4 표](week13_CONTROL.md#2-4-기록-표-이-문서에-계속-쌓는다)에 계속 쌓는다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
./scripts/record_bag.sh motor speed_10        # 다른 터미널에서 녹화
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 1.0}}"   # RB 누른 채
```

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 scripts/speed_report.py bags/speed_10   # 추종 비율, 지연, odom 거리, 멈춤
```

### 2-3. 가감속 (속도 프로파일)

시연 주행은 일정 속도가 아니라 **감속 → 코너 → 재가속**의 반복이다. `mode_manager` 는 속도 명령을 `max_accel`(1.5 m/s²), `max_decel`(3.0 m/s²) 안으로 바꿔 낸다.
실제 차가 이 기울기를 따라가는지 본다.

1. 자율 주행 bag (`record_bag.sh all ...`, 리허설 때) 에서 `/drive`(명령)와 `/odom`(실제)을 `speed_report.py` 로 같이 본다. 출력의 "지연"과 구간별 비율.
2. 명령이 올라갈 때 odom 이 0.3 s 넘게 늦거나, 내려갈 때 넘어가면(속도가 명령보다 오래 높다) 표에 적는다.
3. 늦으면 먼저 `max_accel`·`max_decel` 을 차가 실제로 내는 값으로 낮춘다 (명령이 현실을 넘지 않게). 그다음 VESC 쪽을 본다.

| 날짜 | bag | 상황 | 명령 기울기 | odom 기울기 | 지연 | 메모 |
| --- | --- | --- | --- | --- | --- | --- |
| | | 출발 0 → 1.0 | 1.5 m/s² | | | |
| | | 감속 1.0 → 0.4 (코너) | 3.0 m/s² | | | |

### 2-4. PID 는 어디서 하나

- **속도 루프는 VESC 안에 이미 있다** (VESC Tool 의 speed PID). 우리 스택은 속도 명령(ERPM)을 보내고 VESC 가 맞춘다.
- 그래서 순서는 ① ERPM 게인(거리)이 맞는가 → ② 추종 비율 0.95~1.05 인가 → ③ 지연·오버슈트가 큰가. **③에서 문제일 때만** VESC Tool 의 speed PID 게인을 만진다 (설정 XML 을 먼저 백업, 한 번에 하나).
- 우리 코드에 바깥 PID(odom 으로 명령 보정)를 넣는 것은 ①~③ 으로 안 될 때다. 넣는다면 `control/core/` 에 순수 함수로, 게인은 `safe.yaml` 에 (규칙 1, 3). 총괄과 먼저 이야기한다.

---

## 3. VESC 후진 확인 (12/8, 총괄과 같이)

시뮬에서는 AEB 로 선 뒤 앞이 계속 막혀 있으면 0.3 m 후진하며 빠져나온다(**RECOVER**, [docs/interfaces.md](../docs/interfaces.md)). 3바퀴 완주에 큰 역할을 했다.
**실차는 VESC 가 음수 속도로 제대로 후진하는지 확인하기 전까지 꺼 두었다** (`safe.yaml` 의 `recover_enable: false`). 이 확인이 끝나야 켤 수 있다.

1. **바퀴 띄움**: RB 를 누른 채 아래 명령. 바퀴가 **뒤로** 돌고, 명령을 0 으로 바꾸면 선다.
2. 그때 `/odom` 의 `linear.x` 가 **음수**인지 본다 (AEB 와 RECOVER 거리 계산이 이 부호를 쓴다).
3. **바닥**: 같은 명령으로 1초. 0.4 m 쯤 곧게 뒤로 가는가, 출발이 끊기지 않는가 (스톨).
4. 전진 → 바로 후진 전환을 해 본다 (0.4 → −0.4). ESC 에 따라 "브레이크 후 후진" 이 되어 바로 안 갈 수 있다. 몇 초 걸리는지 적는다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: -0.4}}"   # RB 누른 채, 처음엔 바퀴 띄움
ros2 topic echo /odom --field twist.twist.linear.x                                              # 다른 터미널: 음수인가
```

| 확인 | 결과 |
| --- | --- |
| 바퀴 띄움: 뒤로 돈다, 0 이면 선다 | ____ |
| odom `linear.x` 음수 | ____ |
| 바닥 1초: 간 거리, 스톨 | ____ m, ____ |
| 전진 → 후진 전환에 걸린 시간 | ____ s |

모두 통과하면 총괄이 `recover_enable: true` 로 바꾸고, 박스 앞에서 AEB → 후진을 바닥에서 시험한다 (총괄 담당).

---

## 4. 13주차에서 남은 것

[week13 체크리스트](week13_CONTROL.md#일정과-체크리스트) 중 아직 빈 칸. 특히 **odom 부호와 AEB 바닥 시험은 시연 안전과 직결된다.**

- [ ] odom 부호 + 를 `speed_report.py` 로 확인 ("odom 부호: +1"), AEB 바닥 시험(박스 앞에서 선다) 통과
- [ ] 스톨: 꺾고 출발 0.40 m/s 통과 기록이 있다 (11/30). **`safe.yaml` 의 `mode_manager.min_speed` 는 아직 0.3** 이다. 0.4 로 올릴지 총괄과 정한다
- [ ] lookahead safe ____ m (직선 흔들림 없음, 곡선 테이프 안 밟음)
- [ ] 테스트 샘플을 부호 고친 bag 으로 교체 (`data/samples/<bag>/drive.npz`)

---

## 5. 완주 뒤: 랩타임 (12/12~, 3바퀴 완주가 먼저)

시뮬 3바퀴의 랩은 40~42 s 이고, 최고 속도가 1.0 m/s 에 묶여 있다. 실차 3바퀴 완주가 확인되면 라이다·카메라 담당과 같이 한 단계씩 올린다.

| 단계 | 바꿀 값 | 조건 |
| --- | --- | --- |
| 1 | `wall_follow.speeds` 첫 칸, `max_speed` 1.0 → 1.3 | 2-2 에서 1.2 m/s 추종 확인 |
| 2 | `mode_manager.max_speed` 1.5 → 2.0, `fast.yaml` 로 | 2-3 감속 기울기 확인 |
| 3 | 코너 감속 (`speeds` 둘째·셋째 칸) | 리허설 bag 에서 코너 진입 속도 |

올릴 때마다 시뮬 `sim_watch --laps 3` 으로 먼저 보고 ([SIM_STACK.md](../SIM_STACK.md) 3절), 실차로 간다.

---

## ✅ 체크리스트

- [ ] 1절: 혼 재조립(또는 생략 결정), `servo_min/max`, 직진 편차 ____ cm, 실제 최대 조향 좌 ____ ° / 우 ____ °
- [ ] `max_steer_deg` 네 곳 같은 값 ____, `steering_angle_to_servo_gain` ____, 커밋하고 총괄에게 알림
- [ ] 2-2: 0.4 / 0.6 / 1.0 / 1.2 m/s 추종 비율 0.95~1.05, 실제 속도 오차 10% 이내
- [ ] 2-3: 가감속 표 2줄 이상, 필요하면 `max_accel` / `max_decel` 조정
- [ ] 3절: VESC 후진 4개 확인 통과 → 총괄에게 전달
- [ ] 4절: odom 부호, AEB 바닥 시험, `min_speed` 결정
- [ ] 리허설 bag 1개 이상에서 명령 vs odom 비교
- [ ] (완주 뒤) 5절 1단계
