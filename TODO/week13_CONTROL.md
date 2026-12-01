# 🕹️ 13주차 컨트롤 담당 TODO: 직진 · 스톨 · 속도 · lookahead

> **목표**: 명령한 대로 움직이는 차. 12/3 완주 판단 전에 끝낸다.
> **기준 (12/3)**: AEB가 실차에서 작동 / 0.6 m/s 일정 명령에서 실제 속도 오차 10% 이내 / 4.8 m 직진 좌우 편차 10 cm 이내 / 정지 출발에서 멈춤 없음
> 앞 문서: [week12_MOTOR_CONTROL.md](week12_MOTOR_CONTROL.md). 이 문서는 그 위에서 **11/24 bag 분석으로 바뀐 것**과 이번 주 할 일을 적는다.

| 순서 | 할 일 | 결과물 | 마감 |
| --- | --- | --- | --- |
| 1 | **odom 부호 확인 → AEB 살리기** (가장 먼저) | `speed_report.py` 의 odom 부호 + | 11/26 |
| 2 | 모터 속도 시험 (반복) | 속도별 추종 비율 표, `speed_to_erpm_gain` | 11/28 |
| 3 | 모터 스톨 잡기 | 멈춤 없는 최저 속도 → `min_speed` | 11/28 |
| 4 | 조향 직진 세팅 | `steering_angle_to_servo_offset`, 4.8 m 편차 | 11/28 |
| 5 | lookahead 세팅 | `lane_follow.lookahead_m` (safe, fast) | 12/2 |

---

## 0. 11/24 bag 분석 결과

차선 녹화용 bag 4개(`1124_2055`, `2058`, `2123`, `2124`, 사람이 조이스틱으로 운전)를 분석했다. 직접 돌려 보려면:

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 scripts/speed_report.py ~/2026AUTOLAB_bags/1124_2058     # 요약 + 0.5초 표
```

| # | 발견 | 근거 | 영향 | 절 |
| --- | --- | --- | --- | --- |
| A | **앞으로 가는데 `/odom` 속도가 −** | bag 4개 모두. 영상으로는 분명히 앞으로 간다 | **AEB가 꺼져 있다.** `aeb.py` 는 속도 ≤ 0이면 TTC를 무한대로 본다 | 1 |
| B | **정지에서 출발할 때 0.26~0.34 m/s 명령에 바퀴가 0.3~0.6초 안 돈다** | `2055` 8.2초(0.26), 8.8초(0.34), `2058` 12.9초(0.26) | `min_speed: 0.3` 이 부족하다 | 3 |
| C | **크게 꺾으면(19.5°) 더 잘 멈춘다** | `2058` 21.6~23.8초 0.17~0.27 m/s, `2124` 14.3·16.1초 | 좁은 코너에서 서 버릴 수 있다 | 3 |
| D | 명령을 바꾸면 odom이 0.2~0.3초 늦게 따라온다 | 상관 분석 지연 0.20 s, 0.26 s | AEB 판단과 감속 계획에 넣는다 | 2 |
| E | 일정한 명령이 1초 넘게 이어진 구간이 없다 | 사람이 스틱으로 운전 | 이 bag으로는 ERPM 게인을 판단할 수 없다 | 2 |
| F | 조이스틱은 손을 떼면 0으로 돌아온다 (\|축\| < 0.03) | `/joy` 축 3 | 직진 중 −2.6~−4.8°는 운전자가 스틱을 잡고 있던 것이다 | 4 |
| G | 서보 중심은 크게 틀리지 않은 듯하다 | `2058` 17~18.5초, 명령 −0.5°에서 0.6 m 동안 BEV의 차선 방향이 변하지 않았다 | 짧은 구간이라 4절 시험으로 확정한다 | 4 |
| H | `2123`, `2124` 녹화 중 모든 토픽이 최대 2초씩 끊겼다 | 기록 시각 공백. `/odom` 도 28 Hz(2055, 2058)와 94 Hz(2123, 2124)로 다르다 | 이 두 bag의 지연·비율 값은 믿지 않는다 | 2 |
| I | camera 프리셋 bag에는 `/sensors/core`(VESC 원본)가 없다 | `record_bag.sh camera` | 컨트롤 분석은 **`motor` 나 `all` 프리셋**으로 뜬다 | 0 |

> [!WARNING]
> **1절을 끝낼 때까지 자율주행(RB)은 바퀴를 띄우고만 한다.** AEB가 꺼져 있어서 박스 앞에서 서지 않는다.

### 녹화 프리셋

컨트롤 시험은 모두 `motor` 프리셋으로 뜬다. VESC가 직접 잰 ERPM, 전류, 전압(`/sensors/core`)과 VESC로 보낸 명령(`/commands/motor/speed`)이 들어간다.

```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh motor speed_06      # 이름은 시험마다 바꾼다. Ctrl+C 한 번으로 끝
```

---

## 1. odom 부호 확인 → AEB 살리기 (가장 먼저)

### 1-1. 어디서 뒤집히는지 본다 (5분)

**T1** 드라이버, **T2** 녹화(`motor` 프리셋), **T3** 아래 명령. **바퀴를 띄우고** RB를 누른 채 3초.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.6}}"
```

바퀴가 **앞으로** 도는지 눈으로 본다. 녹화를 끝내고 노트북에서:

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 scripts/speed_report.py bags/<이름>      # "odom 부호", "/sensors/core ERPM 부호", "VESC 로 보낸 ERPM 명령" 을 본다
```

| 보낸 ERPM 명령 | VESC가 잰 ERPM | odom | 뜻 | 고치는 곳 |
| --- | --- | --- | --- | --- |
| + | + | − | 드라이버(`vesc_to_odom`)가 부호를 뒤집는다 | mode_manager 쪽 (1-2) |
| + | − | − | VESC가 반대로 보고한다 | VESC Tool 설정 확인 후 1-2 |
| + | + | + | 이미 맞다 | 없음 |

### 1-2. 고치기 (컨트롤 담당)

> [!IMPORTANT]
> **11/26 config로 고쳤다. 실차 확인은 아직이다 (아래 1-3).**
> 원인: 설치된 `src/external/f1tenth_system/vesc/vesc_ackermann/src/vesc_to_odom.cpp` 102줄이
> `v = (-ERPM - offset) / gain` 으로 VESC가 보고한 ERPM의 부호를 뒤집는다. 명령 쪽(`ackermann_to_vesc.cpp`)은 뒤집지 않는다.
> 그래서 위 표의 첫 줄(+ + −)이다.

고친 방법: `motor_3300.yaml`, `motor_4100.yaml` 에서 **`/vesc_to_odom_node` 에만** 게인과 오프셋을 반대 부호로 준다 (게인 −4614, 오프셋 0).
명령 쪽은 +4614 그대로라 차가 가는 방향은 바뀌지 않는다. yaw rate(속도 × tan(조향) / 휠베이스)와 적분 위치도 함께 바로잡힌다.
드라이버 소스와 mode_manager 는 건드리지 않았다.

> [!WARNING]
> **게인을 다시 재면(5절) 두 곳을 함께 고친다.** `/**` 의 게인이 G 면 `/vesc_to_odom_node` 는 −G, 오프셋도 반대 부호.
> 한쪽만 고치면 `test_config.py::test_odom_gain_undoes_the_driver_sign_flip` 가 실패한다.

### 1-3. 실차 확인 체크리스트 (컨트롤 담당, 바퀴를 띄운 상태부터)

모든 터미널에서 먼저:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
```

**0. 게인이 제대로 올라갔는지** (드라이버를 켠 뒤, 차는 멈춘 채)

```bash
export ROS_DOMAIN_ID=2
ros2 param get /vesc_to_odom_node speed_to_erpm_gain       # -4614.0 이어야 한다
ros2 param get /ackermann_to_vesc_node speed_to_erpm_gain  # 4614.0 이어야 한다
```

- [ ] odom 노드 −4614, 명령 노드 +4614

**1. 바퀴를 띄우고 전진** — 차를 받침대에 올려 바퀴가 바닥에 닿지 않게 한다.
T3에서 1-1의 `ros2 topic pub ... speed: 0.6` 을 RB를 누른 채 3초, T4에서:

```bash
export ROS_DOMAIN_ID=2
ros2 topic echo /odom --field twist.twist.linear.x    # 바퀴가 도는 동안 + 여야 한다
```

- [ ] 바퀴가 **앞으로** 돈다 (눈으로)
- [ ] `linear.x` 가 **+** (0.6 근처)

같은 동작을 한 번 더 하면서 T4 대신 아래를 켜 두면 ①보낸 ERPM ②VESC가 잰 ERPM ③odom 세 부호를 한 번에 판정한다.
10초 안에 RB를 누르고 3초 이상 앞으로 명령한다.

```bash
export ROS_DOMAIN_ID=2
python3 scripts/odom_sign_check.py --live      # 녹화했으면: python3 scripts/odom_sign_check.py bags/<이름>
```

- [ ] **경우 0** (+ + +) 이 나온다. 지금 config(odom 노드 게인 −4614)에서 기대하는 결과다
- 경우 2 (② 가 −) 가 나오면 멈추고 알린다. VESC가 반대로 보고하는 것이라 config 상쇄가 맞지 않다. VESC Tool 모터 방향 설정을 본다

**2. 왼쪽으로 조향하고 전진** (바퀴는 띄운 채)

```bash
export ROS_DOMAIN_ID=2
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.6, steering_angle: 0.3}}"
ros2 topic echo /odom --field twist.twist.angular.z   # 다른 터미널. + 여야 한다 (반시계, REP-103)
```

- [x] 앞바퀴가 **왼쪽**으로 꺾인다 (11/30 현장 확인)
- [x] `angular.z` 가 **+** (11/30, 왼쪽 12° 명령에서 중앙값 `+0.150 rad/s`)

**3. 바닥에서 타일 8칸(4.8 m) 직진** — 출발과 도착에서 odom 위치를 본다.

```bash
export ROS_DOMAIN_ID=2
ros2 topic echo --once /odom --field pose.pose.position   # 출발 때 한 번, 도착 때 한 번
```

- [ ] 도착 x − 출발 x 가 **+**, 약 4.8 m
- [ ] 크기가 10% 넘게 다르면 5절로 게인 **크기만** 보정 (부호는 그대로, 두 곳 함께)

**4. 정지 장애물 앞에서 저속 접근** — 박스를 세우고 0.3~0.5 m/s 로 다가간다. 손은 RB에서 바로 뗄 수 있게.

```bash
export ROS_DOMAIN_ID=2
ros2 topic echo /mode     # 박스 앞에서 STOP 이 나와야 한다
```

- [ ] 박스에 닿기 전에 선다
- [ ] `/mode` 가 STOP, 그리고 T1(드라이버·스택 터미널) 로그에 `STOP: aeb` 가 찍힌다

**5. 기록**

- [ ] 1~4 를 녹화한 bag 으로 `python3 scripts/speed_report.py bags/<이름>` → "odom 부호: +1"
- [ ] 2절 표에 한 줄 추가, `test_drive_stats.py` 의 샘플을 새 bag으로 바꾼다 (2-4)

---

## 2. 모터 속도 시험 (반복)

**한 번에 맞추는 것이 아니다.** 게인이나 VESC 설정을 바꿀 때마다 같은 시험을 다시 돌리고 표에 한 줄씩 쌓는다.

### 2-1. 일정 속도 시험 (바닥, 타일로 실제 거리)

사람이 스틱으로 운전한 bag은 명령이 계속 바뀌어서 비교가 안 된다 (발견 E). **`ros2 topic pub` 으로 일정한 명령**을 준다.

1. 600 mm 타일 줄눈 위에 출발선을 정한다. 8칸 = **4.8 m** 앞 줄눈이 도착선이다. 줄자가 필요 없다.
2. 녹화를 켠다: `./scripts/record_bag.sh motor speed_06`
3. **T3** 명령 (0.6 m/s). 차를 출발선에 두고 RB를 누른다. 도착선을 지나면 RB를 뗀다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.6}}"
```

4. 휴대폰 스톱워치로 출발선~도착선 시간을 잰다 → **실제 속도 = 4.8 ÷ 시간**
5. 0.4, 0.6, 0.8, 1.0 m/s로 반복한다. 속도마다 2번.

### 2-2. bag으로 비교

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 scripts/speed_report.py bags/speed_06
```

| 출력 | 뜻 | 기준 |
| --- | --- | --- |
| 추종 비율 | 일정 구간의 odom ÷ 명령. **VESC가 명령한 ERPM을 내는가** | 0.95~1.05 |
| 지연 | 명령을 바꾼 뒤 odom이 따라오는 시간 | 0.3 s 이하 |
| odom이 잰 거리 | ERPM으로 계산한 거리 | 4.8 m와 비교 → 2-3 |
| 멈춤 | 명령은 있는데 바퀴가 안 돈 구간 | 없음 (3절) |

> [!NOTE]
> odom도 ERPM에서 계산한다. 그래서 "추종 비율 1"은 **바퀴가 명령한 만큼 돈다**는 뜻이지 **차가 그만큼 갔다**는 뜻이 아니다.
> 실제 거리는 타일(4.8 m)과 스톱워치로만 알 수 있다. 둘을 다 본다.

### 2-3. 게인 고치기

- 실제 거리 4.8 m인데 odom이 5.3 m → 차는 덜 갔는데 더 갔다고 믿는다 → **새 게인 = 지금 게인 × odom 거리 ÷ 4.8**
- 실제 속도(스톱워치)가 명령보다 느리고 추종 비율은 1이다 → 게인이 작다. 위 식과 같은 방향이다.
- 추종 비율이 1보다 작다 → 게인 문제가 아니라 VESC가 속도를 못 낸다 (전류 제한, 배터리 전압). `/sensors/core` 의 전류·전압 줄을 본다.

### 2-4. 기록 표 (이 문서에 계속 쌓는다)

| 날짜 | bag | 게인 | 명령 | 스톱워치 실제 | odom 거리 / 4.8 | 추종 비율 | 지연 | 메모 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 11/24 | 1124_2058 | 4614 | 사람 | - | - | 판단 불가 | 0.26 s | odom −, 출발 멈춤 |
| | | | 0.6 | | | | | |

시험이 끝난 bag 하나로 테스트 샘플을 바꾼다 (odom 부호를 고친 뒤):

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 scripts/speed_report.py bags/speed_06 --save-npz data/samples/speed_06/drive.npz
```

---

## 3. 모터 스톨 잡기

**스톨(멈춤)**: 명령은 있는데 바퀴가 안 돈다. 3300 kV 모터는 센서 없이(sensorless) 회전자 위치를 추정하는데, 아주 느릴 때는 추정이 안 돼서 힘을 못 낸다.
0.3 m/s는 ERPM으로 약 1,400(= 4614 × 0.3)이라 이 영역에 가깝다. **정지 상태에서 출발할 때, 크게 꺾었을 때(바퀴가 끌려 부하가 크다)** 가장 잘 멈춘다 (발견 B, C).

### 3-1. 멈추는 속도 재기 (바닥에서. 바퀴를 띄우면 부하가 없어 안 나타난다)

2-1과 같은 방법으로, **정지에서 출발**만 본다. 1.5초 RB, 떼고, 다음 속도.

| 명령 (m/s) | 직진 출발 | 왼쪽 끝까지 꺾고 출발 (`steering_angle: 0.34`) |
| --- | --- | --- |
| 0.25 | ____ | ____ |
| 0.30 | ○ (11/30, 1회) | 1회는 출발 직후 약 0.34초 스톨, 1회는 출발 후 초기 속도 변동 |
| 0.35 | ○ (11/30, 1회) | ○ (11/30, 2회) |
| 0.40 | ○ (11/30, 1회) | ○ (11/30, 2회) |
| 0.50 | ____ | ____ |

꺾고 출발하는 명령:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.35, steering_angle: 0.34}}"
```

칸에는 `speed_report.py` 의 "멈춤" 줄이 있으면 ✗, 없으면 ○를 쓴다.

11/30 시험은 명령과 VESC·odom을 `bags/stall_0*_20261130_22*.csv`에 기록했다. `0.30 m/s` 왼쪽 조향은 `bags/stall_030_left_20261130_220818.csv`에 대응한다. 조향 출발 하한을 정할 때는 `0.30 m/s`의 스톨과 `0.35 m/s`의 출발 성공이 반복되는지 확인한다.

`bags/stall_030_left_repeat_20261130_220936.csv`는 RB 상태를 점검하던 중 출발한 기록이다. 구동 전 별도 출발 허용 절차가 적용된 시험으로 반복 판정한다.

별도 출발 허용 절차를 적용한 재시험(`bags/stall_030_left_controlled_20261130_221535.csv`)에서는 명령 후 약 0.09초에 움직였다. 0.3초 이상 연속 스톨은 없었고, 출발 직후 odom 속도가 반복해서 0으로 떨어졌다. VESC 오류 코드는 0이었다.

같은 절차로 진행한 `0.35 m/s` 왼쪽 조향 재시험(`bags/stall_035_left_controlled_20261130_221744.csv`)에서는 약 0.09초에 출발했고 0.3초 이상 연속 스톨이 없었다. 이번 시험에서 두 차례 통과한 `0.35 m/s`에 3-2절의 여유 `0.05 m/s`를 더하면 `min_speed` 후보는 `0.40 m/s`다.

`0.40 m/s` 왼쪽 조향 재시험(`bags/stall_040_left_controlled_20261130_222212.csv`)에서도 약 0.10초에 출발했고 0.3초 이상 연속 스톨이 없었다. 이 조건에서 두 번 통과한 `0.40 m/s`를 첫 자율주행의 속도 하한으로 권장한다.

### 3-2. 고치는 방법 (위에서부터 하나씩)

1. **`min_speed` 올리기 (바로 할 수 있다)**: 3-1에서 꺾고 출발해도 ○인 가장 느린 속도 + 0.05를 `safe.yaml` 의 `mode_manager.min_speed` 에 넣는다. mode_manager는 0보다 큰 명령을 모두 이 값 이상으로 올리고, 출발도 이 값에서 시작한다. 11/24 bag으로 보면 **0.4 근처**가 될 것이다.
2. **VESC Tool 설정 (VESC 담당과 같이, XML 백업 먼저)**: FOC 설정의 sensorless 관련 항목(Openloop ERPM 등. 펌웨어 버전마다 이름이 조금 다르다)이 출발을 좌우한다. 한 번에 하나만 바꾸고 3-1을 다시 돌린다. 모터에 **홀 센서 선(가는 6핀)**이 있으면 센서 모드로 바꾸는 것이 가장 확실하다.
3. **출발 킥**: 정지 상태(|odom| < 0.05)에서 출발할 때만 0.3초 동안 더 큰 속도를 주는 방법이다. mode_manager 코드를 바꿔야 해서 1, 2로 안 될 때만 한다. **odom 부호(1절)를 먼저 고쳐야 한다.**

> [!IMPORTANT]
> `speed_from_steer` (wall)와 `speed_from_front` (gap)이 내는 가장 느린 속도도 `min_speed` 보다 작으면 의미가 없다. mode_manager가 어차피 올린다. 속도표의 최저값을 `min_speed` 이상으로 맞춘다.

---

## 4. 조향 직진 세팅

### 4-1. 서보 중심 (바퀴 띄움)

[week12 3절](week12_MOTOR_CONTROL.md#3-서보-센터-맞추기-가장-먼저) 그대로 한다. 아직 안 했으면 이것부터.

### 4-2. 4.8 m 직진 (바닥, 타일 줄눈 따라)

1. 앞뒤 바퀴 가운데를 **세로 줄눈** 위에 맞춘다. 줄눈이 자 역할을 한다.
2. 2-1의 명령(0.6 m/s, 조향 0)으로 8칸(4.8 m) 간다. 조이스틱 스틱은 쓰지 않는다 (사람 손이 조향을 넣는다, 발견 F).
3. 멈춘 위치에서 차 가운데와 줄눈 사이를 잰다. **10 cm 이내**가 목표.
4. 왼쪽으로 휘면 `steering_angle_to_servo_offset` 을 0.005씩 바꾼다. 방향은 서보 게인 부호로 정한다: 게인이 −면 오프셋을 **키울수록 오른쪽**으로 꺾인다.

| 회차 | 오프셋 | 4.8 m 편차 (cm, 왼쪽 +) |
| --- | --- | --- |
| 1 | 0.5304 | ____ |
| 2 | | |

> [!TIP]
> 카메라 담당의 BEV로도 확인할 수 있다. 직진하는 동안 `all` 프리셋으로 녹화하면, BEV의 세로 줄눈 기울기가 변하지 않아야 한다.
> 11/24 `2058` 에서는 명령 −0.5°로 0.6 m 가는 동안 차선 방향이 0.5° 안에서 유지됐다. 중심이 크게 틀리지 않았다는 뜻이다.

### 4-3. 최대 조향각

[week12 6-2절](week12_MOTOR_CONTROL.md#6-2-최대-조향각과-축간-거리)로 잰다. 바뀐 점:

- 조이스틱 스틱 끝은 **0.34 rad = 19.5°** 다 (`joy_teleop.yaml` 의 `scale`). 서보의 진짜 한계가 아니다. 진짜 한계를 보려면 `ros2 topic pub /drive ... steering_angle: 0.40` 처럼 큰 값을 넣되, **서보에서 "지잉" 소리가 나면 바로 멈춘다.**
- 결과는 `safe.yaml` 의 `max_steer_deg` 와 `mode_manager.max_steer_deg` 에 **같은 값**으로 넣는다.
- 축간 거리(`wheelbase`)는 odom과 pure pursuit의 조향각 계산에 쓴다 (5절).

**11/30 받침대 시험.** 축간 거리는 `32.2~32.3 cm`로 재측정했고 `vesc.yaml`과 `safe.yaml`에 `0.323 m`를 적용했다. 바퀴 각도는 영상 `좌우각.mp4`에서 중앙 위치 대비 타이어 무늬의 회전으로 추정했다.

| 조향 명령 | VESC 적용 서보값 | 현재 게인으로 환산한 명령각 | 왼쪽 앞바퀴 | 오른쪽 앞바퀴 |
| --- | --- | --- | --- | --- |
| 왼쪽 20° | 0.1500 | 왼쪽 약 20.0° | 33~35° | 27~28° |
| 오른쪽 20° | 0.8500 | 오른쪽 약 13.1° | 18~20° | 20~22° |

로그는 `bags/steering_limits_odom_20261130_182551.csv`와 `bags/steering_angle_video_20261130_182744.csv`에 저장했다. 위 영상값은 받침대 위 각 바퀴의 회전량이다. 제어에 쓸 유효 최대 조향각은 바닥에서 좌우 회전 반경을 재고 축간 거리로 환산해 정한다.

---

## 5. lookahead 세팅

### 5-1. 지금 값과 이유

카메라 담당 분석(11/24)으로 waypoint가 **1.0~2.5 m의 7점**으로 바뀌었다 (시연 차선 폭 1.5~2.0 m 예상). lookahead도 같이 옮겼다.

| 파라미터 | 전 | 지금 | 이유 |
| --- | --- | --- | --- |
| `safe.yaml` `lane_follow.lookahead_m` | 1.0 | **1.5** | 폭 1.5 m 차선에서 양쪽 테이프가 실제로 보이는 거리 (1.04 m부터) |
| `fast.yaml` `lane_follow.lookahead_m` | 1.25 | **1.75** | safe보다 0.25 m 멀리 |
| 허용 범위 | | 1.0 ~ 2.5 | `test_config.py` 가 waypoint 범위 밖을 막는다 |

pure pursuit: `조향각 = atan(wheelbase × 2y / L²)`. y는 lookahead L 거리에 있는 waypoint의 옆 위치다.

| L | 차선 중심이 옆으로 0.3 m 떨어졌을 때 조향각 | 최대 조향(20°)이 되는 옆 거리 |
| --- | --- | --- |
| 1.0 m | 8.5° | 0.73 m |
| 1.5 m | 3.8° | 1.64 m |
| 2.0 m | 2.1° | 2.91 m |

L이 길수록 부드럽고 늦게 반응한다. 시연 차선은 넓어서(차폭 약 0.3 m, 양옆 여유 0.6 m 이상) **흔들림 없이 부드러운 쪽**이 유리하다.

### 5-2. 맞추는 순서

1. **오프라인 (카메라 담당이 `lane_waypoints` 를 구현한 뒤)**: bag의 BEV마다 waypoint를 구하고 `pure_pursuit` 로 조향각을 계산해, **같은 순간 사람이 준 조향(`/ackermann_cmd`)과 비교**한다. 방향(부호)이 같고 크기가 비슷하면 L이 적당하다. 사람보다 늘 크게 꺾으면 L을 키운다.
2. **실차, 연습 차선 직선**: safe(0.8 m/s, L 1.5)로 가운데에서 0.3 m 치우쳐 출발한다.
   - 좌우로 2번 넘게 흔들린다 → L을 0.25 키운다
   - 가운데로 돌아오는 데 2 m 넘게 걸린다 → L을 0.25 줄인다
3. **실차, 곡선 (좌회전)**: 안쪽 테이프를 밟는다 → L을 줄인다 (긴 L은 코너를 안쪽으로 자른다)
4. fast는 safe에서 찾은 L + 0.25로 시작해 1.2 m/s로 같은 시험을 한다.

| 프로필 | 속도 | L | 직선 흔들림 | 수렴 거리 | 곡선 | 메모 |
| --- | --- | --- | --- | --- | --- | --- |
| safe | 0.8 | 1.5 | | | | |
| fast | 1.2 | 1.75 | | | | |

값을 바꾸면 테스트를 돌린다:

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/bringup/test/test_config.py src/control/test/test_lane_ctrl.py
```

> [!NOTE]
> `pure_pursuit` 구현은 카메라 담당의 몫이다 ([week12_CAMERA.md](week12_CAMERA.md) 3-3). 컨트롤 담당은 **값(L, 속도, 조향 한계)**을 맞춘다.
> 구현이 늦어지면 같이 한다. 테스트는 `src/control/test/test_lane_ctrl.py` 다.

---

## 6. week12 문서에서 고칠 점

| week12 위치 | 지금 쓰여 있는 것 | 고칠 점 |
| --- | --- | --- |
| 4절 최저 속도 | 바퀴를 띄우고 "고르게 도는 가장 느린 속도" | 띄우면 부하가 없어 스톨이 안 보인다. **바닥에서, 정지 출발, 꺾은 채로** 잰다 (3-1) |
| 5절 ERPM 게인 | `odom 거리 = 도착 x − 출발 x` | 지금 odom이 −라 거리가 음수로 나온다. 1절을 먼저 하거나 절댓값을 쓴다. 거리 표시는 줄자 대신 **타일 8칸 = 4.8 m** |
| 5절 | 스틱으로 운전 | 명령이 계속 바뀌어 비교가 안 된다. `ros2 topic pub` 일정 명령 (2-1) |
| 4·5절 녹화 | `motor` 프리셋 | 그대로 맞다. 카메라 담당이 뜬 `camera` 프리셋 bag으로는 VESC 원본이 없어 분석이 안 된다 |
| 6-1절 직진 | 왼쪽 스틱만 쓰고 5 m | 사람 손이 조향을 넣는다 (11/24 bag에서 −2.6~−4.8°). `ros2 topic pub` 조향 0 명령으로, 타일 줄눈 4.8 m (4-2) |
| 6-2절 최대 조향 | 오른쪽 스틱 끝 | 스틱 끝은 19.5°로 묶여 있다 (4-3) |
| 목표 | 1 m/s 오차 10%, 5 m 편차 10 cm | 그대로. 거리만 4.8 m (타일) |
| 마감 | 11/22~11/25 | 남은 항목은 이 문서 일정으로 옮긴다 |

---

## 7. 이번 bag 분석으로 더 할 것

1. **AEB 실차 시험 (1절 다음)**: 바퀴를 띄운 상태가 아니라 바닥에서, 0.5 m/s로 종이 상자를 향해 간다. 상자 앞에서 서는지 본다. `ttc_margin`(0.1 m)은 LiDAR에서 차 앞끝까지 실측해서 넣는다.
2. **감속 지연 반영**: odom이 명령을 0.2~0.3초 늦게 따라온다 (발견 D). AEB의 `ttc_engage_s: 0.4` 가 이 지연과 제동 거리를 덮는지 1번 시험으로 확인한다. 상자에 닿으면 0.1씩 올린다.
3. **녹화 끊김 보고 (발견 H)**: 시험 bag마다 `ros2 bag info` 의 `/odom` Count ÷ Duration이 일정한지 본다. 끊기면 카메라 담당·총괄에게 알린다. 끊긴 bag의 지연·비율 값은 버린다.
4. **배터리 전압 기록**: 같은 명령이라도 전압이 떨어지면 최고 속도와 출발 힘이 줄어든다. 시험마다 `speed_report.py` 의 전압 범위를 2-4 표 메모 칸에 적는다.

---

## 일정과 체크리스트

| 날짜 | 할 일 |
| --- | --- |
| 11/25 | 1-1 부호 확인 (5분) |
| 11/26 | 1-2 고치기, AEB 바닥 시험 (7-1). 고친 방법을 팀에 공유 |
| 11/27~28 | 2절 속도 시험, 3절 스톨, 4절 직진 |
| 11/30~12/2 | 5절 lookahead (카메라 담당 고전 검출이 되면) |
| **12/3** | 완주 판단 |

- [ ] odom 부호 + (`speed_report.py`), AEB 바닥 시험 통과
- [ ] 0.4 / 0.6 / 0.8 / 1.0 m/s 추종 비율 0.95~1.05, 실제 속도 오차 10% 이내
- [ ] 꺾고 정지 출발해도 멈춤 없는 `min_speed` ____ m/s
- [ ] 4.8 m 직진 편차 ____ cm (10 cm 이내), 오프셋 ____
- [x] 축간 거리 `0.323 m`, 왼쪽 전진 회전 시 odom 각속도 양수
- [ ] 바닥 회전 반경으로 유효 최대 조향각 좌 ____ ° / 우 ____ ° 확인 (받침대 시험은 4-3절)
- [ ] lookahead safe ____ m, fast ____ m (직선 흔들림 없음, 곡선 테이프 안 밟음)
- [ ] 테스트 샘플을 부호 고친 bag으로 교체 (`data/samples/<bag>/drive.npz`)
- [ ] config 커밋, bag 공유 드라이브

막히면: [FULLSTACK.md 문제 해결 표](../FULLSTACK.md#문제-해결)
