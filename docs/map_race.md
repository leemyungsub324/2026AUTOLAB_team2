# 맵 기반 주행 (feat/map-race): 매핑 → 측위 → 글로벌 경로 추종

2차 시도용 속도형 스택이다. 트랙을 한 번 매핑해 두고, 그 지도 위의 최소 곡률 레이스라인을 pure pursuit 로 따라간다.
측위가 나빠지거나, 경로를 벗어나거나, 경로 위에 장애물이 있으면 반응형 스택(REACTIVE)으로 넘긴다.
구조는 [ForzaETH race_stack](https://github.com/ForzaETH/race_stack) (ros2-humble) 를 가볍게 옮긴 것이다.

| ForzaETH | 우리 | 위치 |
| --- | --- | --- |
| state_estimation (IMU 회전 + EKF) | `state_estimation.launch.py` | bringup |
| cartographer f110_2d.lua / f110_2d_loc.lua | `team2_2d.lua` / `team2_2d_loc.lua` | bringup/config/cartographer |
| global planner (중심선 → 최소 곡률 → 속도) | `plan_raceline` (numpy, 오프라인) | planner |
| PP 제어기 + sector_tuner | `track_follow` (`speed_scale`, `sector_*`) | control |
| state machine (GB_TRACK ↔ 회피) | `race.py` (GB_TRACK ↔ REACTIVE) | mode_manager |

새 패키지는 `planner` 하나다. 나머지는 기존 패키지에 넣었다.

```text
/scan_filtered ─┬→ cartographer (측위) ─ TF map → odom ─┐   /odom (+IMU) → EKF ─ TF odom → base_link, /odometry/filtered
                ├→ loc_quality ─ /loc_quality ──────────┼──────────────────────────────────┐
                │                                        ↓                                  ↓
maps/<이름>/raceline.csv → global_path ─ /global_trajectory → track_follow ─ /drive_track, /track_status → mode_manager → /drive
                └→ wall_follow, gap_follow (REACTIVE) ─ /drive_wall, /drive_gap ─────────────────────────────↗
```

## mode_manager 의 선택

`use_global_path: true` (map_race.launch.py 가 켠다) 이면 스캔마다 아래를 본다.

| GB_TRACK 을 쓸 수 없는 이유 | 기준 (`safe.yaml`) |
| --- | --- |
| 측위 품질이 낮다 (NaN 포함) | `/loc_quality` < `min_loc_quality` 0.5 |
| 경로 추종 상태가 없다 | `/track_status` 가 `status_timeout_s` 넘게 없거나 `valid` 가 false |
| 경로에서 벗어났다 | `|lateral_error|` > `max_lateral_error` 0.3 m |
| 카메라 차선과 경로가 다르다 | `camera_dev` > `max_camera_dev` 0.5 m (차선이 안 보이면 보지 않는다) |
| 경로 위에 장애물 | `path_blocked` (실제 LiDAR 점이 앞 2 m 경로의 ±0.25 m 안) |

이유가 `n_gb_exit` (3) 스캔 이어지면 REACTIVE, 이유가 없는 상태가 `n_gb_enter` (20) 스캔 이어지면 GB_TRACK.
REACTIVE 안에서는 지금의 WALL / GAP / LANE 규칙(fsm.py)이 그대로 돈다. feat/reactive 를 merge 하면 그 규칙이
WALL ↔ GAP (+ LANE 백업)으로 바뀌고, 이 선택 로직은 그대로다. AEB 는 어느 모드에서든 `/scan_filtered` 로 동작한다.

## 실행 순서

모든 터미널에서 먼저:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash        # zsh는 setup.zsh
```

### 0. 처음 한 번: 설치와 odom 체크리스트

```bash
export ROS_DOMAIN_ID=2
./scripts/setup.sh                                 # cartographer, slam_toolbox, robot_localization, map_server 설치
./scripts/build.sh --packages-up-to bringup        # planner 패키지와 새 메시지
```

**odom 체크리스트** (지도는 odom 을 믿고 만든다. 하나라도 틀리면 지도가 뒤집히거나 휜다)

- [ ] 앞으로 가면 `/odom` 의 `twist.linear.x` 가 + 다 (11/24 bag 은 − 였다. TODO/week13_CONTROL.md 1절)
- [ ] `speed_to_erpm_gain`: 바닥 타일(600 mm) 8칸 = 4.8 m 를 밀고 가서 `/odom` 위치 변화가 4.8 m ± 5%
- [ ] `steering_angle_to_servo_offset`: 직진 명령으로 4.8 m 에서 좌우 10 cm 안
- [ ] 제자리에서 한 바퀴 돌린 뒤(손으로) yaw 가 360° ± 10° (IMU 를 쓸 때는 `/sensors/imu/raw` 의 각속도 z 부호도 왼쪽 회전에서 +)
- [ ] `ros2 topic list | grep imu` 로 IMU 토픽 이름 확인. `ekf_imu.yaml` 과 다르면 고친다. 품질이 나쁘면 `imu:=false`

### 1. 매핑

차를 손으로 밀거나 조이스틱(LB)으로 천천히(0.5 m/s 이하) 한 바퀴 돌고, 출발점을 지나 몇 m 더 간다.

```bash
# 터미널 1: 드라이버
export ROS_DOMAIN_ID=2
ros2 launch bringup drivers.launch.py camera_serial:=25320907
```

```bash
# 터미널 2: 매핑. rviz 에서 /map 을 보며 루프가 닫히는지 확인한다
export ROS_DOMAIN_ID=2
ros2 launch bringup mapping.launch.py
```

```bash
# 터미널 3: 다 돌았으면 저장. maps/track1/ 에 track1.pbstream, track1.png, track1.yaml, track1_planner.*
export ROS_DOMAIN_ID=2
./scripts/save_map.sh track1
```

bag 으로 할 때 (all 프리셋으로 뜬 bag, `/scan` 과 `/odom` 필요):

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup mapping.launch.py bag:=$HOME/2026AUTOLAB_bags/lap1                       # Cartographer
ros2 launch bringup mapping.launch.py bag:=$HOME/2026AUTOLAB_bags/lap1 slam:=slam_toolbox    # 비교
```

### 2. planner 맵 편집

`maps/track1/track1_planner.png` 를 그림판(GIMP, 그림판 등)으로 연다. 측위용 `track1.png` 는 고치지 않는다.

- 차선 구간: 벽이 없어서 통로가 열려 있다. **노란 테이프 자리에 검은 선(3 px 이상)** 을 그려 통로를 닫는다.
  타일 줄눈(600 mm)을 기준으로 위치를 잡는다. 지도 1 px = 5 cm.
- 잡음: 통로 안의 작은 점은 지운다(흰색). 0.5 m² 보다 작은 섬은 planner 가 알아서 무시한다.
- 출발점이 통로 안(흰색)이어야 한다. Cartographer 지도는 매핑을 시작한 자리가 (0, 0) 이다.

### 3. 레이스라인

```bash
export ROS_DOMAIN_ID=2
ros2 run planner plan_raceline maps/track1/track1_planner.yaml                  # 출발 (0, 0, 0)
ros2 run planner plan_raceline maps/track1/track1_planner.yaml --start 0 0 0     # 출발 위치·방향 지정
```

`maps/track1/raceline.csv` 와 `raceline_preview.png` (회색 중심선, 파랑 느림 → 빨강 빠름) 가 생긴다.
"고리로 닫히지 않는다" 오류가 나면 2절의 선이 끊겼거나 통로에 갈림길이 있다.

### 4. 측위 확인 (주행 없이)

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup localization.launch.py map:=track1 with_scan_filter:=true
ros2 topic echo /loc_quality --field data      # 다른 터미널. 차를 밀며 본다
```

rviz: Fixed Frame `map`, `/map`, `/scan_filtered`, TF. 차선 구간에서도 스캔이 지도 벽과 계속 겹쳐야 한다.

### 5. 주행

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup map_race.launch.py map:=track1 profile:=safe camera_serial:=25320907
ros2 topic echo /mode --field data       # 다른 터미널. GB_TRACK / WALL / GAP
```

경로만 시험: `force_mode:=GB_TRACK` (장애물 앞에서는 AEB 로 선다).

### 시뮬레이터

f1sim_ms 가 지도, map → base TF, odom 을 내므로 Cartographer 없이 planner 와 track_follow 를 시험한다.

```bash
# 터미널 1
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash && source ~/f1sim_ms/install/setup.bash
ros2 launch f1tenth_gym_ros autolab_sim_launch.py
```

```bash
# 터미널 2: 시뮬레이터 지도에 테이프를 그린 planner 맵 → 레이스라인 → 주행
export ROS_DOMAIN_ID=2
ros2 run planner plan_raceline <planner 맵 yaml> --start 4.70 -1.50 1.5708 --out /tmp/raceline.csv
ros2 launch bringup map_race.launch.py sim:=true profile:=sim_race raceline:=/tmp/raceline.csv
```

## 파라미터

| 파일 | 이름 | 값 | 뜻 |
| --- | --- | --- | --- |
| planner.yaml | `margin` | 0.30 | 벽·테이프에서 남길 거리. 1.2 m 트랙이면 경로가 옆으로 ±0.3 m 만 움직인다 |
| | `v_max`, `a_accel` | 2.5, 3.0 | fast.yaml 의 mode_manager 한계와 같다. motor_sim 의 `v_max`, `a_max` 가 구현되면 그 값으로 |
| | `hole_max_m2` | 0.5 | 통로 안의 이보다 작은 섬(장애물)은 무시한다 |
| | `max_steer_deg`, `wheelbase`, `kappa_safety` | 20, 0.25, 0.8 | 곡률 상한 = tan 20° / 0.25 × 0.8 = 1.16 1/m (반경 0.86 m) |
| | `min_clearance` | 0.35 | 곡률을 펼 때 벽에서 지킬 최소 거리. 0.25 면 안쪽 모서리에 너무 붙었다 |
| vehicle.yaml | `a_lat`, `a_brake` | 4.0, 5.0 | 곡률 속도 한계와 감속 (motor_sim 과 같은 파일) |
| safe.yaml `track_follow` | `speed_scale` | 0.4 (fast 0.7) | 경로 속도에 곱한다. 시뮬레이터에서 0.6 이면 오른쪽 위 굽은 곳에서 AEB |
| | `lookahead_*` | 1.0 s × 속도, 0.8~1.5 m (fast 1.75) | |
| | `sector_starts_m`, `sector_scales` | [0], [1.0] | 구간별 속도 배율. rviz 에서 `/track_status` 의 s 를 보고 나눈다 |
| | `blocked_half_width_m` | 0.25 | 경로 막힘 판단 폭. planner `margin` 보다 작아야 벽이 안 걸린다 |
| safe.yaml `loc_quality` | `range_max_m`, `tol_m` | 6.0, 0.1 | |
| safe.yaml `mode_manager` | `min_loc_quality` 외 | 위 표 | |
| team2_2d.lua | `max_range` 12, `min_range` 0.1, 해상도 0.05, 서브맵 45 스캔 | | TEA 20 Hz 한 바퀴 = 스캔 하나 |

## 시험한 것 (11/26)

| 시험 | 결과 |
| --- | --- |
| pytest | 344 passed. 중심선(링, 경기장, 장애물 섬), 최소 곡률, 속도 프로파일, 측위 품질, 경로 추종, GB 선택 |
| planner on 시연 트랙 시뮬레이터 지도 (테이프 그림) | 한 바퀴 25.0 m, 예상 10.7 s (2.5 m/s 상한), 통로 반폭 최소 0.38 m |
| 시뮬레이터 AUTO, speed_scale 0.4 | **110 초에 3.7 바퀴** (약 30 s/바퀴), AEB 없음. GB_TRACK 2/3, 장애물마다 REACTIVE(GAP)로 넘어갔다가 복귀 |
| 시뮬레이터 GB_TRACK 고정 | 장애물 앞에서 AEB 로 섬 (맞는 동작: 경로는 장애물을 무시한다) |
| 곡률 상한 넣은 planner (시뮬레이터 지도) | 상한 없을 때 최대 3.8 1/m (차선 구간 90° 코너) → 1.20 1/m. 한 바퀴 25 m, 코너 최저 속도 1.0 → 1.9 m/s |
| 곡률 상한 경로로 시뮬레이터 AUTO | 0.46 바퀴에서 섬 (두 번 같은 자리). 왼쪽 위 코너를 1 m/s 로 도는 중 **AEB 오작동**: TTC 를 직선으로 재서 정면 0.75 m 의 바깥 벽을 충돌로 본다. 멈춘 뒤 앞이 0.6 m 넘게 비지 않아 풀리지 않는다. 경로를 벗어나지는 않았다 (횡오차 −0.03 m, 벽 여유 0.25 m 이상) |

시뮬레이터 주행은 `pure_pursuit` (카메라 담당) 와 wall·gap·cluster 함수(라이다 담당)를 scratchpad 의 참조 구현으로 채워서 봤다.
그 구현은 커밋하지 않았다. Cartographer, EKF, slam_toolbox 는 아직 띄워 보지 못했다 (설치 전, `/scan` 이 든 bag 없음).

## 남은 일

| # | 할 일 | 담당 |
| --- | --- | --- |
| 1 | odom 체크리스트 (0절). 특히 부호 | 컨트롤 |
| 2 | `pure_pursuit` 구현. 지금은 track_follow 가 경고만 내고 mode_manager 는 REACTIVE 로 간다 | 카메라 |
| 3 | `all` 프리셋으로 트랙 두세 바퀴 bag 뜨기 (`/scan`, `/odom`, `/sensors/imu*` 포함) | 총괄 |
| 4 | 3의 bag 으로 오프라인 매핑: Cartographer 와 slam_toolbox 의 루프 닫힘 비교 | 총괄 |
| 5 | 3의 bag 으로 측위: 차선 구간에서 `/loc_quality` 값 보고 `min_loc_quality` 정하기 | 총괄 |
| 6 | ~~레이스라인 곡률 상한~~ (11/26 완료: `limit_curvature`). plan_raceline 이 상한을 넘는 점 수를 경고한다 | 총괄 |
| 7 | **AEB 가 굽은 곳에서 잘못 선다** (위 시험). 조향 방향으로 휘어진 경로를 따라 TTC 재기, 또는 굽은 곳 속도(sector) 낮추기. 멈춘 뒤 풀리는 조건(`aeb_clear_dist`)도 1.2 m 트랙에 맞추기 | 총괄 + 하드웨어·컨트롤 |
| 8 | `tools/motor_sim` 의 `v_max`, `a_max` 가 구현되면 planner.yaml 에 반영 | 하드웨어·컨트롤 |
| 9 | feat/reactive merge (REACTIVE 가 /scan_int 를 쓰게) | 총괄 |

## 실차에서 확인할 것

- [ ] `ros2 run tf2_ros tf2_echo map base_link` 가 매핑·측위 중 계속 나온다
- [ ] 매핑 후 rviz 에서 덕트 벽이 두 겹으로 보이지 않는다 (루프 닫힘)
- [ ] 측위: 차선 구간을 지날 때 `/loc_quality` 가 `min_loc_quality` 아래로 떨어지는 구간과 길이
- [ ] 측위: 출발점이 매핑 출발점과 다르면 초기 위치를 맞추는 방법이 필요하다 (지금은 같은 자리에서 출발한다고 가정)
- [ ] `/track_status` 의 `lateral_error` 가 직선에서 ±5 cm 안
- [ ] 차선 구간에서 `camera_dev` 값 (pure_pursuit, lane 함수 구현 뒤). 레이스라인이 차선 가운데에서 0.3 m 까지 벗어나므로 0.5 m 기준이 맞는지
- [ ] 장애물 봉투를 경로 위에 두면 `path_blocked` → REACTIVE(GAP) → 지나간 뒤 GB_TRACK 복귀
- [ ] Orin CPU: cartographer + 나머지 노드에서 `/scan_filtered` 20 Hz 유지 (`ros2 topic hz`)
