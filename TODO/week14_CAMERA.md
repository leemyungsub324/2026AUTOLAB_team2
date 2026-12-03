# 📷 14주차 카메라 담당 TODO: 직각 코너 해결 → 모델 waypoint 다듬기 → 실차 확인

> 기간 12/7~12/13. 12/17 최종 시연(3바퀴 × 2회) 전 마지막 개발 주간이다. **재학습은 이번 주에 하지 않는다** (데이터만 모아 둔다).
> 완료 기준은 모든 파트가 같다: **시뮬 `sim_watch --laps 3` 통과 + 실차 bag 1개 이상으로 확인.**
>
> 담당 파일: `perception/core/lane.py`(고전 검출), `perception/core/camera.py`, `lane_model`, `control/core/lane_ctrl.py` 의 `pure_pursuit`, `config/safe.yaml` 의 `lane_detector`·`lane_model`·`lane_follow`.
> `mode_manager`(모드 전환)는 총괄 담당이다.

| 날짜 | 할 것 |
| --- | --- |
| 12/7 | 1절 시뮬에서 LANE 직접 돌려 보기, 4절 차선 폭 실측 |
| 12/8~9 (중간) | 2절 직각 코너 원인 확인과 해결 방법 결정, 구현 시작. 12/9 에 방법과 첫 시뮬 결과 공유 |
| 12/10~11 | 2절 구현 마무리, 3절 모델·고전 비교 |
| 12/12~13 | 실차 bag 확인, 리허설 |

---

## 0. 지금 상태 (12/2 시뮬)

시연 트랙을 복원한 시뮬(`autolab_track`, 가상 카메라)에서 **고전 검출만으로** 차선 구간을 따라가고, AUTO 로 3바퀴를 돈다 (랩 40~42 s).
그런데 **한 바퀴에 한 번, 차선 아래쪽 → 오른쪽으로 꺾이는 직각 코너에서 바깥으로 밀려** 덕트 입구 끝에 막힌다 (AEB → 시뮬에서는 후진으로 빠져나옴).
실차는 후진(RECOVER)이 꺼져 있어서 **그대로 서면 완주 실패**다. 이번 주 1순위가 이것이다.

> 직각 코너는 **아직 해결되지 않았다.** 아래는 원인 분석까지다. 해결 방법을 정하고 구현하는 것이 이번 주 일이다.

### 0-1. 그때 기록 (12/2, `/lane_state` 와 `/drive_lane`)

차를 차선 아래쪽 (2.5, −4.9) 에 동쪽으로 놓고 달렸다. 오른쪽 차선의 중앙은 x = 4.55 (테이프 3.85 와 5.25 의 가운데) 다.

| 시각 | 차 위치 | 방향 | 보이는 테이프 | 마지막 waypoint (x, y) | 조향 명령 |
| --- | --- | --- | --- | --- | --- |
| 1.5 s | (3.15, −4.91) | 358° | 2개 | (2.46, +0.45) | +0.9° |
| 1.9 s | (3.50, −4.94) | 354° | **1개** | (2.34, +1.15) | +5.1° |
| 2.5 s | (3.99, −4.91) | 6° | 1개 | (2.08, +1.66) | **+9.0°** |
| 3.3 s | (4.59, −4.67) | 29° | 1개 | (1.48, +2.12) | +16.6° |
| 4.4 s | (5.01, −3.96) | 73° | 1개 | (1.99, +1.58) | +16.1° |
| 4.6 s | **(5.03, −3.79)** | 81° | 1개 | | **AEB** |

- 코너 직전에 테이프가 하나로 줄고, 그 뒤 1초 동안 조향이 5~9° 에 머문다. 최대(20°)는 코너를 지난 뒤에야 나온다.
- 결과적으로 오른쪽 차선 중앙(4.55)보다 **0.45 m 바깥(5.03)** 으로 올라가 바깥 덕트 끝(5.25, −2.8)에 막힌다.
- 차의 최소 회전 반경은 약 0.9 m 다 (20°, 축간 0.323 m). 이 코너를 차선 가운데로 돌려면 **코너보다 약 0.9 m 앞(x ≈ 3.66)에서 최대로 꺾기 시작**해야 한다.

### 0-2. 원인 후보 (`lane.py` 의 `lane_waypoints`)

1. **선을 y = f(x) 로 맞춘다.** 직각 코너 뒤의 테이프는 차 기준으로 거의 옆(+y)으로 뻗어서, x 는 거의 같고 y 만 변한다. x 의 함수로는 표현할 수 없고, 1~2차 다항식은 직각을 완만한 곡선으로 뭉갠다.
2. **테이프가 하나만 보이면 y 방향으로 `lane_width_m / 2` 만큼 옮긴다.** 선이 꺾인 곳에서는 "y 방향"이 차선의 안쪽 방향이 아니다. 게다가 `lane_width_m` 은 1.17 m (12/01 bag 중앙값) 인데 시뮬 트랙의 차선 폭은 왼쪽 1.5, 아래 1.2, 오른쪽 1.4 m 다 (실제 트랙은 4절에서 잰다).
3. **`lane_follow` 의 lookahead 가 1.5 m 고정이다.** 코너에서는 목표점이 코너 너머로 넘어가거나, 반대로 코너를 덜 반영한 점을 고른다.

---

## 1. 시뮬에서 LANE 직접 돌려 보기 (12/7)

설치는 [SIM_STACK.md](../SIM_STACK.md) 1절. 시뮬레이터에 **가상 카메라**가 있어서 `/flir_camera/image_raw` 를 낸다 (우리 실차 카메라와 같은 토픽, 480×300).
가상 장면은 바닥 타일과 노란 테이프만 그린다. 실차 영상과 색·조명이 다르므로 **HSV 값은 시뮬에 맞추지 않는다.** 코너 같은 **기하** 문제를 보는 데 쓴다.

```bash
# 터미널 1: 시뮬레이터
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros autolab_sim_launch.py sx:=2.5 sy:=-4.9 stheta:=0.0
```

```bash
# 터미널 2: 우리 노드, LANE 만
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 launch bringup stack.launch.py profile:=sim force_mode:=LANE
```

```bash
# 터미널 3: 보기
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic echo /lane_state                 # valid, num_lines(보이는 테이프 수), x, y (waypoint 7개)
ros2 topic echo /drive_lane --field drive   # lane_follow 의 조향·속도
```

rviz 에서 `Add` → `By topic` → `/lane_bev` → `Image` 로 BEV 를 같이 본다.
차를 코너 앞에 다시 놓으려면 rviz 의 **2D Pose Estimate** (또는 [SIM_STACK.md](../SIM_STACK.md) 2절의 `/initialpose` 명령).

**코너 장면을 샘플로 남긴다.** 2절의 테스트에 쓴다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 bag record -o bags/sim_corner /flir_camera/image_raw /ego_racecar/odom   # 코너를 한 번 지나가면 Ctrl-C
python3 scripts/extract_samples.py bags/sim_corner --every 5 --max 20         # data/samples/sim_corner/image_0000.png ...
```

---

## 2. 직각 코너 해결 (1순위)

### 2-1. 먼저 원인을 확인한다 (12/8)

1절 샘플 이미지로 `lane_mask` → `lane_waypoints` 를 노트북에서 직접 돌려, **waypoint 를 BEV 위에 그려** 본다.
0-2 의 세 원인 중 무엇이 가장 큰지 그림으로 확인한다 (예: 테이프 하나일 때 중심선이 바깥으로 밀려 있는가, 꺾인 테이프의 다항식이 직선처럼 펴졌는가).

### 2-2. 해결 방법 후보 (하나 이상 골라 12/9 에 공유)

| 후보 | 바꿀 곳 | 내용 | 장점 / 주의 |
| --- | --- | --- | --- |
| A. 선을 호길이로 표현 | `lane.py` | 테이프 픽셀을 선을 따라 정렬한 점열로 바꾸고, x(s), y(s) 를 각각 맞춘다 (s = 선을 따라 간 거리). 꺾인 선도 표현된다 | 근본 해결. 함수 구조가 바뀌어 테스트를 다시 써야 한다 |
| B. 한 선일 때 법선 방향으로 옮기기 | `lane.py` | y 방향 대신 선의 **법선 방향**으로 차선 폭의 절반만큼 안쪽으로 옮긴다 | 작은 수정. A 와 같이 쓰면 좋다 |
| C. 보이는 폭 기억하기 | `lane.py` (+ 상태가 필요하면 노드) | 두 선이 다 보일 때 잰 폭을 기억했다가 한 선일 때 쓴다. 고정 `lane_width_m` 대신 | 구간마다 폭이 달라도 맞는다. 상태는 노드에 두고 core 는 값을 받기만 한다 (규칙 1) |
| D. 코너에서 lookahead·속도 줄이기 | `lane_ctrl.py`, `lane_follow` | waypoint 의 곡률이 크면 lookahead 를 1.0 m 로, 속도를 0.5 m/s 로 | 원인을 고치는 것은 아니지만 바로 효과가 있다. 시뮬로 확인 |

- 고르는 기준: **12/13 까지 실차에서 확인할 수 있는가.** A 가 부담되면 B + C + D 로 시작한다.
- waypoint 형식(7개, `waypoint_dists_m` 의 호길이)은 **바꾸지 않는다.** 모델 출력과 `lane_follow` 가 이 형식을 쓴다. 바꾸려면 먼저 `docs/interfaces.md` 를 고친다 (규칙 5).

### 2-3. 완료 기준

- 1절 샘플로 만든 pytest: 고치기 전에는 실패, 고친 뒤 통과 (규칙 6).
- 시뮬 `force_mode:=LANE`, (2.5, −4.9) 에서 출발: 코너를 돈 뒤 **x = 4.55 ± 0.15** 로 덕트 입구에 들어가고 AEB 가 없다.
- 시뮬 AUTO 로 `sim_watch --laps 3`: 멈춤 0, `RECOVER` 비율 0% 에 가깝게 (지금 3%).

```bash
cd ~/2026AUTOLAB_team2
source install/setup.bash
python3 scripts/sim_watch.py --laps 3
```

---

## 3. onnx 모델로 waypoint 더 잘 만들기 (학습은 나중에)

지금 구조: `lane_model` 이 BEV → waypoint 7개를 내고, `lane_follow` 의 `select_path` 가 **고전 결과와 `max_model_dev_m`(0.15 m) 안에서 맞을 때만** 모델을 쓴다. 고전이 차선을 못 찾으면 모델만으로는 달리지 않는다.
시뮬 3바퀴는 `use_model:=false` (고전만) 로 돌았다. **모델이 실제로 얼마나 쓰이는지 아직 모른다.**

### 3-1. 모델이 몇 Hz 로, 얼마나 자주 쓰이는가 (Jetson, 실차 bag)

```bash
# 터미널 A: 우리 노드 + 모델 (Jetson 에서)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 launch bringup stack.launch.py profile:=safe force_mode:=LANE use_model:=true
```

```bash
# 터미널 B: 차선 bag 의 영상만 재생
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 bag play bags/lane_1 --topics /flir_camera/image_raw
```

```bash
# 터미널 C
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
ros2 topic hz /lane_waypoints_model      # 목표 30 Hz 이상 (TensorRT fp16)
ros2 topic hz /lane_state                # 고전 검출
```

| 볼 것 | 기준 |
| --- | --- |
| 모델 Hz | 30 이상. 안 나오면 `providers` 순서와 `trt_fp16` 확인 |
| 모델과 고전의 최대 차이 분포 | 대부분 0.15 m 안. 밖이면 그 장면을 모은다 (재학습 데이터) |
| 테이프 하나만 보이는 장면에서 모델 | 고전보다 나은가? 나으면 3-2 |

### 3-2. 모델을 더 잘 쓰는 방법 (재학습 없이)

- **두 결과가 다를 때 규칙 다듬기**: 지금은 0.15 m 넘게 벌어지면 무조건 고전이다. 테이프 하나일 때(고전이 약할 때)만 허용 폭을 넓히는 식으로 바꿀 수 있다 (`select_path`, 파라미터로).
- **시간 방향 평활**: 프레임마다 waypoint 가 튀면 이전 값과 섞는다 (노드에서 상태를 들고, core 는 순수 함수로).
- 어느 쪽이든 **시뮬 → 실차 bag** 순서로 숫자가 좋아질 때만 남긴다.

### 3-3. 재학습용 데이터만 모아 둔다

- 직각 코너, 테이프 하나만 보이는 장면, 덕트 입구(테이프 끝) 장면을 실차 bag 에서 표시해 둔다 ([week13_rosbag.md](../docs/archive/week13_rosbag.md) 3-3 처럼 구간을 적는다).
- 2절에서 고전 검출을 고치면 **라벨도 바뀐다** (고전이 라벨러다). 그래서 재학습은 2절이 끝난 뒤 한 번에 한다.

### 3-4. 주력 결정

[mission_plan](../docs/mission_plan.md) 의 중간 점검 규칙: 실차 1바퀴 완주가 늦어지면 **카메라 구간은 고전 경로가 주력**이다.
12/11 에 3-1 결과로 시연 때 `use_model` 을 켤지 끌지 총괄과 정한다.

---

## 4. 실측 (12/7, 하드웨어 담당과 같이)

| 값 | 어디에 | 지금 | 실측 |
| --- | --- | --- | --- |
| 차선 폭: 왼쪽 직선 (테이프 중심 사이) | `lane_detector.lane_width_m` (구간마다 다르면 2-2 C) | 1.17 (12/01 bag BEV 중앙값) | ____ m |
| 차선 폭: 아래 직선 | | | ____ m |
| 차선 폭: 오른쪽 직선 | | | ____ m |
| 직각 코너 수와 위치 | 2절 시험 위치 | 시뮬 4곳 | ____ |
| 테이프 끝 ~ 덕트 시작 거리 | `lane_follow.lost_hold_s` 근거 | 0 (시뮬) | ____ m |

`lane_width_m` 을 바꾸면 BEV 정지 구간에서 두 테이프 간격이 실측과 같은지 다시 본다 ([week13_rosbag.md](../docs/archive/week13_rosbag.md) 5절).

---

## ✅ 체크리스트

- [ ] 시뮬 `force_mode:=LANE` 으로 코너 장면 재현, `sim_corner` 샘플 저장
- [ ] 2-1 원인 그림 (BEV + waypoint) 1장, 12/9 에 공유
- [ ] 2-2 에서 고른 방법 ____ 구현, 샘플 pytest 통과, `test_lane.py` failed 0
- [ ] 시뮬 코너 통과: 덕트 입구 x = ____ (4.55 ± 0.15), AEB 0
- [ ] `sim_watch --laps 3` 통과, RECOVER ____ %
- [ ] 차선 폭 3곳 실측해 `safe.yaml` 반영
- [ ] Jetson 모델 ____ Hz, 모델 사용 비율 ____ %
- [ ] 재학습용 장면 목록 (bag, 구간)
- [ ] 12/11 `use_model` 결정
- [ ] 실차 차선 구간 bag 1개 이상으로 코너 확인
