# 반응형 주행 (feat/reactive): `/scan_int` 하나로 전 구간

1차 시도용 안전형 스택이다. 카메라로 본 노란 테이프를 LiDAR 와 같은 "벽"으로 바꿔서, 트랙 전체를
LiDAR 구간처럼 달린다. 차선 구간(1/4)을 따로 달리지 않으므로 모드 전환 경계가 없다.

```text
/scan → scan_filter → /scan_filtered ─┬──────────────────────────→ mode_manager: AEB, 장애물 판단 (실제 LiDAR만)
                                      └→ local_grid ─ /scan_int ─┬→ wall_follow → /drive_wall ┐
/flir_camera/image_raw → lane_detector ─ /tape_points ─↗         └→ gap_follow  → /drive_gap  ┼→ mode_manager → /drive
                              └ /lane_state → lane_follow → /drive_lane (백업) ───────────────┘
```

| 모드 | 언제 | 무엇으로 |
| --- | --- | --- |
| GAP | 기본. 차선 구간과 장애물 포함 전 구간 (`use_wall: false`, 11/26 결정) | `/scan_int` |
| WALL | `use_wall: true` 일 때만. WALL 기본 + 장애물 때 GAP | `/scan_int` |
| LANE | `/scan_int` 가 `grid_timeout_s` 넘게 끊겼을 때 (local_grid 가 죽음) | `/lane_state` |
| STOP | AEB, 스캔 끊김, 예외 | AEB 는 `/scan_filtered` 만 본다. 테이프 앞에서는 급정거하지 않는다 |

## 실행 순서

모든 터미널에서 먼저:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash        # zsh는 setup.zsh
```

### 1. 노트북: bag 으로 테이프 → 벽 확인 (차 없이)

```bash
export ROS_DOMAIN_ID=2
./scripts/build.sh --packages-up-to bringup                                     # local_grid 패키지가 새로 생겼다
source install/setup.bash
ros2 launch bringup tape_replay.launch.py bag:=$HOME/2026AUTOLAB_bags/1124_2058 # bag 재생 + 노드 + rviz
```

rviz 에서 볼 것

| 표시 | 정상 |
| --- | --- |
| `tape_points` (노랑) | 테이프 위에만 찍힌다. 안내판·콘에는 없다 |
| `local_grid` | 테이프가 차 옆과 뒤에 남는다. 차가 가는 방향으로 끌려가면 `odom_reversed` 가 틀렸다 |
| `scan_int` (빨강) | 테이프 자리에 벽. 차가 차선 가운데면 좌우 대칭 |

11/24 bag 은 `/odom` 부호가 뒤집혀 있어서 `odom_reversed:=true` 가 기본이다. 부호를 고친 뒤 뜬 bag 은
`odom_reversed:=false` 를 붙인다. 11/24 bag 에는 `/scan` 이 없어서 LiDAR 벽(흰색)은 안 보인다.

### 2. 노트북: 시연 트랙 시뮬레이터

f1sim_ms 의 `autolab_sim_launch.py` 가 시연 트랙과 가상 카메라를 낸다. 터미널 두 개:

```bash
# 터미널 1: 시뮬레이터
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.$(basename $SHELL) && source ~/f1sim_ms/install/setup.$(basename $SHELL)   # bash 는 .bash, zsh 는 .zsh
ros2 launch f1tenth_gym_ros autolab_sim_launch.py
```

```bash
# 터미널 2: 우리 노드. mount_tf:=true 는 시뮬레이터에 없는 base_link → laser, camera TF 를 낸다
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.$(basename $SHELL)
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true   # 우리 노드는 시스템 numpy 1 로
```

설치, numpy 2 와 `PYTHONNOUSERSITE=1` 이 필요한 이유, 문제 해결은 [SIM_STACK.md](../SIM_STACK.md).

### 3. 차

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907
```

### 4. 차: 차선 감시 켜기 (모델을 감시에만)

학습 모델로 `/scan_int` 의 통로 가운데를 감시하고, 계속 어긋나면 속도 상한만 낮춘다. 조향은 그대로, STOP 은 내지 않는다.
켜기 전에 `scripts/lane_monitor_replay.py` 로 bag 을 평가한다. 자세한 것은 [lane_monitor.md](lane_monitor.md).

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907 monitor:=true   # lane_follow 는 고전 경로 그대로
ros2 topic echo /lane_dev                                                                # 다른 터미널: 편차 (m), NaN = 판단 불가
```

## 파라미터 (`safe.yaml`)

`local_grid`

| 이름 | 값 | 뜻 |
| --- | --- | --- |
| `size_m`, `res_m` | 6.0, 0.05 | 차 가운데 6 m 격자, 5 cm 칸 |
| `max_age_s`, `max_travel_m` | 3.0, 2.0 | 본 지 이 시간이 지났거나 이만큼 달렸으면 지운다. 1 s / 1 m 로는 테이프가 차 옆에 오기 전에 지워졌다 (카메라가 1.2 m 앞부터 본다) |
| `lidar_memory` | true | 뒤 60° 사각과 드롭아웃을 최근 LiDAR 점으로 채운다 |
| `tape_lidar_radius_m` | 0.1 | 테이프 덩어리의 가장 가까운 끝에 LiDAR 점이 있으면 서 있는 물체(안내판, 콘)로 보고 버린다 |
| `range_min` | 0.1 | LiDAR 바로 옆 기억 점은 버린다. 점 하나가 넓은 각도를 1 cm 벽으로 덮는다 |
| `odom_reversed` | false | `/odom` 속도 부호가 뒤집혀 있으면 true |
| `odom_max_speed_mps` | 10.0 | 이보다 빠르게 뛰면 odom 리셋으로 보고 기억을 비운다 |
| `camera_offset_window_s` | 5.0 | 카메라 stamp 의 시계 차이를 이 시간 동안의 최솟값으로 뺀다 |

`lane_detector` 의 테이프 (`tape_*`)

| 이름 | 값 | 뜻 |
| --- | --- | --- |
| `tape_hsv_low`, `tape_hsv_high` | [18, 55, 90], [40, 255, 255] | 폰 사진 시작값. 11/24 FLIR BEV 4장에서 확인 (`test_tape.py`). 새 bag 으로 다시 맞춘다 |
| `tape_min_area_px` | 100 | 11/24 테이프 없는 장면의 잡음 덩어리가 최대 89 px |
| `tape_max_width_m` | 0.25 | 덩어리 두께. 11/24 테이프는 먼 쪽이 번져 최대 0.18 m |

1.2 m 트랙에 맞춘 값: `gap_follow.bubble_radius` 0.3 → 0.2, `gap_follow.half_width` 0.2 → 0.25,
`mode_manager.corridor_width` 0.6 → 0.7, `alongside_half_width` 0.8 → 0.65, `lane_width_m` 1.75 → 1.2.
`waypoint_dists_m` 는 그대로다 (1.2 m 차선에서 양쪽 테이프가 0.88 m 부터 보인다. 바꾸면 모델을 다시 학습해야 한다).

## 시험한 것 (11/26)

| 시험 | 결과 |
| --- | --- |
| pytest | 314 passed. core: 격자 이동, 셀 만료, 레이캐스트, HSV 마스크, 시계 보정 |
| 11/24 bag 재생 (`1124_2058`) | 테이프가 `/scan_int` 벽이 된다. 움직이는 동안 ±45° 에 0.5~0.7 m, ±90° 에 0.35~0.5 m |
| 시연 트랙 시뮬레이터 | 테이프가 보인 뒤 약 1.3 m 달리면 차 옆(90°)에 남는다. 비공개 참조 구현으로 GAP 은 차선 구간 출발에서 0.9 바퀴를 달렸다. WALL 은 오른쪽 위 급한 좌회전에서 벽에 닿았다. 3 바퀴는 아직 못 했다 |

시뮬레이터 주행은 wall·gap 함수(라이다 담당)를 scratchpad 의 참조 구현으로 채워서 봤다. 그 구현은 커밋하지 않았다.

## 남은 일

| # | 할 일 | 담당 |
| --- | --- | --- |
| 1 | `/odom` 부호 고치기. 고치면 `odom_reversed` 를 false 로 두고 bag 재생도 false | 컨트롤 (week13 1절) |
| 2 | `cam_height_m`, `cam_pitch_deg` 를 추정값(0.221 m, 6.45°)으로 바꾸기. 지금 값이면 테이프가 실제보다 약 20% 가깝게 나온다 (1.2 m 차선이 0.96 m) | 카메라 |
| 3 | wall, gap, cluster 함수 구현 | 라이다 |
| 4 | GAP 단일 체제로 정했다 (11/26). 시뮬레이터에서 GAP 은 안쪽 코너 바로 옆의 장애물(왼쪽 위)에서 한 번 막혔다. `bubble_radius`, `disparity_threshold`, `half_width` 튜닝 | 라이다 |
| 5 | HSV 를 FLIR bag 으로 다시 맞추기. A형 안내판·주황 콘이 찍힌 bag 이 필요하다 | 카메라 |
| 6 | `/scan` 이 든 bag (all 프리셋) 으로 `tape_replay` 다시 보기 | 총괄 |

## 실차에서 확인할 것

- [ ] `ros2 topic hz /scan_int` 가 약 20 Hz. `/tape_points` 는 카메라와 같은 Hz
- [ ] 카메라 `header.stamp` 와 받은 시각의 차이 (11/24: 2.477 s 일정). `camera.yaml` 의 `adjust_timestamp` 를 false 로 바꿔 보고 차이가 0 에 가까워지는지 본다. local_grid 는 어느 쪽이든 보정한다
- [ ] 차선 가운데 세웠을 때 `/scan_int` 의 ±90° 가 약 0.6 m 로 좌우 대칭
- [ ] A형 안내판과 콘을 테이프 옆에 두고 rviz 에서 `tape_points` 에 안 나오는지
- [ ] 테이프 앞에서 AEB 가 걸리지 않는지 (`STOP: aeb` 가 차선 구간에서 나오면 안 된다)
- [ ] local_grid 를 죽였을 때 (`Ctrl-C` 로 그 노드만) 0.15초 안에 `/mode` 가 LANE
- [ ] `scripts/latency_report.py --live` 로 스캔 → 명령 지연. local_grid 가 더하는 시간
- [ ] 정지 후 출발: `max_age_s` 동안 서 있으면 옆 테이프가 지워진다. 출발 직후 흔들리면 늘린다

차선 감시 (`monitor:=true`, [lane_monitor.md](lane_monitor.md)):

- [ ] Jetson 에서 lane_model 이 TensorRT 실행기로 뜨는지 (로그 `실행 장치 TensorrtExecutionProvider`), `ros2 topic hz /lane_waypoints_model` 15 Hz 이상
- [ ] 차선 가운데에 세웠을 때 `/lane_dev` 0.05 m 이하
- [ ] 차를 차선 안에서 좌우로 10 cm 옮겨도 `/lane_dev` 가 거의 변하지 않음 (둘 다 같이 움직여야 정상)
- [ ] 덕트 구간에서 `/lane_dev` 가 NaN (모델 valid=false)
- [ ] 테이프 옆에 노란 안내판을 두고 HSV 가 속으면 `/lane_dev` 가 커지고 CAP 로그가 뜨는지
- [ ] `monitor:=true` 로 3바퀴: 정상 주행에서 CAP 이 걸리지 않는지
