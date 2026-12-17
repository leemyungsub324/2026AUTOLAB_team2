# 인터페이스 약속

팀원이 따로 코드를 짜도 합쳤을 때 맞물리도록 하는 약속이다. 바꾸려면 코드보다 이 문서를 먼저 고친다.

## ROS 도메인

2조는 `ROS_DOMAIN_ID=2` 를 쓴다. 아래 토픽은 모두 도메인 2에 있다. 도메인이 다르면 오류 없이 토픽만 안 보인다.

| 무엇 | 도메인을 정하는 곳 |
| --- | --- |
| `stack`, `drivers`, `race` launch로 띄운 노드 | launch 파일이 직접 지정 (`bringup/bringup/domain.py`) |
| `scripts/record_bag.sh` | 스크립트가 직접 지정 |
| `ros2 topic`, `ros2 run`, rviz, 시뮬레이터 | 터미널 값. `export ROS_DOMAIN_ID=2` 필요 |

값을 바꾸려면 `domain.py`, `record_bag.sh`, `setup.sh` 와 문서를 함께 고친다. `test_ros_domain.py` 가 어긋난 곳을 잡아 준다.

## 좌표계와 부호

`scan_filter` 를 거친 뒤에는 REP-103을 따른다. 장착 보정(yaw 오프셋, 좌우 반전)은 `scan_filter` 에서만 한다.

| 값 | 약속 |
| --- | --- |
| 스캔 좌표 | x 전방, y 왼쪽, 각도 0 = 정면, 반시계 + |
| 무효 빔 | `/scan_filtered` 에서 전부 NaN (TEA 드라이버는 0.0으로 내보낸다) |
| 조향각 `steering_angle` | 왼쪽 + (rad) |
| waypoint `LaneState.x`, `y` | 후륜축(base_link) 기준. x 전방, y **왼쪽** + (m) |
| 카메라 pitch | 아래로 숙인 각도가 + (도). IRCV 수업 코드와 같다 |
| BEV 그림 | 위쪽 = 전방, 왼쪽 = 차 왼쪽. 380 × 300 px, 1 cm/px (x 0.2~4.0 m, y ±1.5 m) |
| 목표점 `LocalPath.x`, `y` | 후륜축(base_link) 기준. x 전방, y **왼쪽** + (m). 마지막 점이 목표점 |
| `center_error` 반환값 | 차가 통로 중앙보다 **오른쪽**이면 + (m). 중앙선이 왼쪽에 있으므로 wall 목표점의 y 와 같은 부호다 (`heading_gain` 0이면 값도 같다) |
| `corridor_heading` 반환값 | 통로가 차 정면에서 돌아 있는 각도. **왼쪽** + (rad). wall 목표점은 이 방향으로 돌린다 |

조향 식 (gap, wall, 차선 모두 같은 pure pursuit)
- 목표점 (x, y) 가 왼쪽(y +)이면 왼쪽(+)으로 꺾는다. `steer = atan(wheelbase × 2y / (x² + y²))`
- 벽은 `steer_mode: pid` 로 예전 방식 `steer = +PID(y)` (= `+PID(center_error)`) 으로 되돌릴 수 있다.
- 목표점이 후륜축 옆이나 뒤(x <= 0)면 그쪽으로 최대 조향한다. wall 의 코너가 이렇게 나온다.

## 토픽

| 토픽 | 타입 | 발행 → 구독 | QoS |
| --- | --- | --- | --- |
| `/scan` | sensor_msgs/LaserScan | ydlidar_ros2_driver → scan_filter | best-effort |
| `/scan_filtered` | sensor_msgs/LaserScan | scan_filter → dwa_planner (또는 wall_planner, gap_planner), mode_manager | best-effort |
| `/path_wall`, `/path_gap` | msgs/LocalPath | wall_planner, gap_planner (local_planner) → wall_follow, gap_follow (control) | 기본 |
| `/path_dwa` | msgs/LocalPath | dwa_planner (local_planner) → wall_follow, gap_follow. `planner:=dwa` 일 때만. 두 추종 노드가 `/path_wall`, `/path_gap` 대신 이것을 구독한다 (launch remap) | 기본 |
| `/dwa_state` | std_msgs/String | dwa_planner → 디버깅. 고른 조향, 막히지 않은 길이, 코스 기억 위치(s, d, psi, 다음 꼭짓점 k), goal, 계획 속도 `v_plan`(걸러진 값), `raw`(거르기 전), `by`(정한 항목: curve/tail/stop/clear/corner) | 기본 |
| `/course_remaining` | std_msgs/Float32 | dwa_planner → mode_manager (덕트 출구 판정). `planner:=dwa course:=cw\|ccw` 일 때만 값이 있다 | 기본. 스캔마다. 코스 기억이 아는 **덕트 끝까지 남은 거리 (m)**. 끝을 지났으면 0 이하. 코스 기억이 꺼져 있거나 아직 시작 전(덕트 안에서 출발)이면 NaN. `steer_by_memory: false`(course_ccw.yaml) 면 기억은 이 값만 내고 DWA goal·코너 속도에는 안 쓴다 |
| `/sensors/imu` | vesc_msgs/VescImuStamped | vesc_driver → dwa_planner (코스 기억, `yaw_source: imu`) | best-effort 로 구독. `imu.angular_velocity.z` 는 **deg/s**, 왼쪽 + (1201_2022 bag: odom 회전 속도의 57.2 배) |
| `/flir_camera/image_raw` | sensor_msgs/Image | spinnaker_camera_driver → lane_detector | RELIABLE |
| `/lane_bev` | sensor_msgs/Image (bgr8) | lane_detector → lane_model, rviz | RELIABLE |
| `/lane_state` | msgs/LaneState | lane_detector(고전 검출) → lane_follow, mode_manager | 기본 |
| `/lane_waypoints_model` | msgs/LaneState | lane_model(학습 모델) → lane_follow | 기본 |
| `/drive_wall`, `/drive_gap`, `/drive_lane` | ackermann_msgs/AckermannDriveStamped | wall_follow, gap_follow, lane_follow → mode_manager | 기본 |
| `/drive` | ackermann_msgs/AckermannDriveStamped | mode_manager → ackermann_mux | 기본. `speed` 는 0 이상이다. 음수(후진)는 `RECOVER` 일 때만 |
| `/teleop` | ackermann_msgs/AckermannDriveStamped | joy_toggle (mode_manager 패키지. `rb_toggle:=false` 면 joy_teleop) → ackermann_mux | 기본. 자율 ON 일 때는 내지 않는다 |
| `/autonomy` | std_msgs/Bool | joy_toggle → 디버깅, rosbag | 기본. RB 토글 상태. true 면 자율 ON |
| `/ackermann_cmd` | ackermann_msgs/AckermannDriveStamped | ackermann_mux → ackermann_to_vesc | 기본 |
| `/odom` | nav_msgs/Odometry | vesc_to_odom → mode_manager (AEB 속도), dwa_planner (이동 거리) | 기본. 부호: 전진하면 `twist.linear.x` +, 왼쪽(반시계)으로 돌면 `twist.angular.z` + (REP-103) |
| `/mode` | std_msgs/String | mode_manager → 디버깅, rosbag, `scripts/sim_watch.py`, dwa_planner (LANE → WALL/GAP 에서 코스 기억을 다시 맞춘다) | 기본. 값은 `LANE`, `WALL`, `GAP`, `STOP`, `RECOVER` |

`/course_remaining` 을 받는 mode_manager 는 값이 NaN 이거나 `course_timeout_s` 넘게 끊기면 출구를 모른다고 보고
예전 규칙(차선 + 양쪽 벽 없음, `n_lane`)으로 LANE 에 들어간다. 덕트 입구(LANE → WALL)에서 코스 기억이 다시 시작될 때까지는
이전 바퀴의 0 이하 값이 남아 있으므로, mode_manager 는 LANE → WALL 뒤 `lane_exit_m` 보다 큰 값을 한 번 본 다음부터 출구 판정에 쓴다.

LiDAR 구간은 계획과 추종을 나눈다. 계획은 "어디로 갈지"(목표점)와 "앞이 얼마나 비었는지"(clearance)만 정하고,
조향각과 속도는 추종이 정한다. 차선 구간도 같은 모양이다 (lane_detector 가 계획, lane_follow 가 추종).

```text
/scan_filtered ─┬→ wall_planner ─ /path_wall ─→ wall_follow ─→ /drive_wall ┐
                └→ gap_planner  ─ /path_gap  ─→ gap_follow  ─→ /drive_gap  ┴→ mode_manager
```

위는 `planner:=wall_gap` 일 때다. `planner:=dwa` (기본, 최종 버전) 일 때는 이렇게 바뀐다. 모드 전환과 AEB 는 그대로다.
`/path_dwa` 가 valid=false 면 두 추종 모두 선다 (wall_follow 의 `lost_speed` 를 launch 에서 0 으로).

```text
/scan_filtered, /odom, /sensors/imu, /mode → dwa_planner ─ /path_dwa ─┬→ wall_follow ─→ /drive_wall ┐
                                                                      └→ gap_follow  ─→ /drive_gap  ┴→ mode_manager
```

- `stamp` 는 계획에 쓴 스캔의 시각이다. 추종의 PID 는 이 시각 차로 dt 를 구한다.
- 속도 = min(clearance 로 정한 속도, 조향각 표의 속도). 계획은 속도를 정하지 않는다.
- 예외: `dwa_planner` 는 고속 설정(fast.yaml 의 `max_lat_accel` > 0)에서 원호 곡률·정지 거리·좁은 틈·코스 기억 코너로 정한
  계획 속도를, wall_follow 가 그 속도를 내는 clearance 로 바꿔 보낸다 (`speed_to_clearance`, 원래 값보다 크게는 안 보낸다).
  메시지는 그대로다. safe 에서는 꺼져 있어 원래 clearance 를 보낸다.

차선 구간의 흐름은 다음과 같다. 고전 검출이 심판이고 모델은 그 위에 얹는다.

```text
/flir_camera/image_raw → lane_detector ─ /lane_state ────────────────────────┐
                              └ /lane_bev → lane_model ─ /lane_waypoints_model ┴→ lane_follow → /drive_lane
```

- `lane_detector` 가 왜곡 보정과 IPM을 한 번에 해서 BEV를 만든다. IPM은 여기서만 한다.
- `mode_manager` 는 `/lane_state.valid` (고전 검출)만 보고 LANE 모드 진입을 판단한다.
- `lane_follow` 는 모델 출력이 신선하고 고전 waypoint 와 `max_model_dev_m` 이내로 맞을 때만 모델을 따른다.
  `lane_model` 이 없거나 죽으면 고전 경로로 달린다. 고전이 차선을 못 찾으면 모델만으로는 달리지 않는다.
- `/lane_bev` 는 구독자가 있을 때만 발행한다.

노출 제어(`exposure_node`, `exposure.launch.py`)는 따로 띄우는 선택 기능이다. `/image_raw` 를 구독하고 토픽은 내지 않으며, `/flir_camera` 의 `exposure_time` 파라미터를 바꾼다.

`lane_detector` 코드에서는 `/image_raw` 를 구독하고, launch가 `/flir_camera/image_raw` 로 연결한다.
시뮬레이터나 다른 카메라는 `image_topic:=` 인자로 바꾼다.

**AEB는 실제 LiDAR(`/scan_filtered`)만 본다.** 카메라 테이프를 벽으로 바꾼 가상 스캔으로는 급정거하지 않는다.
테이프는 넘어가도 차가 부서지지 않지만, 테이프 앞에서 급정거하면 완주를 못 한다. `mode_manager` 는 이 토픽을
코드에 고정해 두고(`AEB_SCAN_TOPIC`), `test_publish_on_command.py` 가 검사한다.

**AEB로 선 뒤 앞이 계속 막혀 있으면 조금 후진한다 (`RECOVER`).** 차가 멈추면 앞이 `aeb_clear_dist` 보다 가까운 채로
남을 수 있고, 그러면 AEB가 영원히 풀리지 않는다 (2026-12-02 시뮬: 앞 0.58 m 에서 정지, 해제 거리 0.6 m).
- `recover_enable: true` 일 때만 한다. `safe.yaml` 은 `false`, `fast.yaml` 과 `sim.yaml` 은 `true` 다.
  VESC 후진은 12/10 bag(1718~1742) LB 후진에서 측정 ERPM 이 음수로 나와 확인했다.
- AEB 가 아니어도 갇히면 같은 후진을 한다: 선택된 제어기가 속도 0 이하를 내고 정면과 원하는 쪽 원호가 모두
  `aeb_clear_dist` 안에서 막혀 있을 때다 (1210_1739: DWA 가 코너 벽에 붙어 경로를 못 찾고 15 초 섰다).
- AEB가 `recover_after_s` 넘게 풀리지 않으면 `recover_speed` 로 `recover_dist` 만큼(또는 `recover_max_s` 동안) 후진한다.
  조향은 앞쪽 좌우 중 빈 쪽의 반대로 최대만큼 꺾는다. 후진하면서 차 머리가 빈 쪽으로 돈다.
- 차 뒤 상자(`recover_rear_x`, `recover_rear_half_width`) 안에 점이 보이면 후진하지 않는다. TEA 는 뒤 60° 가 사각이라
  바로 뒤는 못 본다. 대신 후진 거리를 짧게 두어, 방금 앞으로 지나온 길만 되돌아가게 한다.
- 후진이 끝나면 멈추고 AEB 해제를 다시 판단한다. 풀리면 이전 모드로 돌아간다. AEB 한 번에 `recover_max_tries` 번
  후진해도 안 풀리면 더는 후진하지 않고 STOP 으로 남는다.
- `/mode` 는 `RECOVER`, 로그는 `RECOVER: ...` 이다. STOP 로그(`STOP: aeb`)와 구분된다.

`mode_manager` 는 선택된 제어기의 명령이 도착하면 바로 `/drive` 를 낸다. 감시 타이머(`watchdog_rate_hz`)는
마지막 발행 뒤 `republish_after_s` 가 지나면 다시 내서, 명령이 끊겼을 때도 STOP 이 계속 나가게 한다.
스캔에서 명령까지의 지연은 `scripts/latency_report.py` 로 잰다.

QoS가 맞지 않으면 메시지가 조용히 안 온다.
- 스캔은 드라이버가 best-effort로 내므로 구독도 `qos_profile_sensor_data` 를 쓴다.
- 이미지는 RELIABLE이다. 큰 메시지를 best-effort로 받으면 프레임이 뭉텅이로 빠진다.
  (실측, 0.77 MB 30 Hz: best-effort 최대 간격 0.30초, RELIABLE 0.045초)

## 메시지

`msgs/LaneState.msg`

```text
std_msgs/Header header
bool      valid        # 경로를 믿을 수 있는가. false면 x, y 는 비어 있다
uint8     num_lines    # 보이는 테이프 선 수 0, 1, 2. 모델 출력에서는 항상 0
float32[] x            # m, 후륜축(base_link) 기준 전방. 가까운 점부터
float32[] y            # m, 왼쪽 +. x 와 길이가 같다
```

waypoint 의 개수와 거리는 `safe.yaml` 의 `lane_detector.waypoint_dists_m` 이 정한다 (1.0~2.5 m 의 7점. 시연 차선 폭 1.5~2.0 m 에서 양쪽 테이프가 1.0~1.3 m 부터 보이기 때문이다. 2026-11-24 에 0.5~2.0 m 에서 바꿨다).
모델은 같은 거리로 학습해야 하고, 그 값은 모델 폴더의 `meta.json` 에 적힌다.

모델 폴더 (`models/<이름>/`, 커밋하지 않는다)

| 파일 | 내용 |
| --- | --- |
| `model.onnx` | 입력 (1, 3, 380, 300) BGR 0~1, 출력 (1, 14) = [x1, y1, …, x7, y7] ÷ `norm_m` |
| `meta.json` | `{"bev_size": [300, 380], "waypoint_dists_m": [...], "norm_m": 1.0}` |

`msgs/LocalPath.msg` (LiDAR 계획 → 추종)

```text
std_msgs/Header header   # stamp = 계획에 쓴 스캔의 시각, frame_id = base_link
bool      valid          # 따라갈 경로가 있는가. false면 x, y 는 비어 있다
float32[] x              # m, 후륜축(base_link) 기준 전방. 가까운 점부터, 마지막 점이 목표점
float32[] y              # m, 왼쪽 +. x 와 길이가 같다
float32   clearance      # m, 정면으로 비어 있는 거리. 속도를 정하는 데 쓴다. 막힌 것이 없으면 inf
```

`valid=false` 일 때 추종은 조향 0, 속도 `lost_speed` 를 낸다 (gap 0 = 정지, wall 은 느리게 직진).

## core 함수

numpy 배열 입출력, rclpy import 없음. 자세한 설명은 각 함수의 docstring에 있다.

```python
# perception/core/scan_utils.py
normalize_scan(ranges, angle_min, angle_inc, yaw_offset, flip, range_min, range_max) -> (ranges, angles)
crop_fov(ranges, angles, fov_deg) -> (ranges, angles)
cluster_scan(ranges, angles, break_dist, break_ratio) -> list[Cluster]   # Cluster: idx_start, idx_end, points(N,2), length
find_obstacles(clusters, corridor_width, d_obs, max_obstacle_len) -> list[Cluster]

# perception/core/camera.py  (IRCV camsim/real.py 와 이름·규약이 같다)
scale_intrinsics(K, src_size, dst_size) -> K
ground_homography(K, pitch_deg, height_m, cam_x_m) -> H            # 지면 (x, y, 1) → 이미지
ground_to_image(points, H) -> pixels,  image_to_ground(pixels, H) -> points
grid_size(x_range, y_range, res) -> (width, height)
ground_to_grid(points, x_range, y_range, res) -> pixels            # 지면 → BEV 픽셀
grid_to_ground(rows, cols, x_range, y_range, res) -> points        # BEV 픽셀 → 지면
bev_maps(K, D, image_size, pitch_deg, height_m, cam_x_m, x_range, y_range, res) -> (map_u, map_v)

# perception/core/lane.py
lane_mask(bev, params) -> mask
lane_waypoints(mask, params) -> (xs, ys, valid, num_lines)

# perception/core/model_io.py
bev_to_input(bev) -> (1, 3, H, W) float32
output_to_waypoints(output, dists_m, norm_m, max_dist_ratio) -> (xs, ys, valid)

# perception/core/scan_stats.py
valid_span_deg(ranges, angles) -> (min_deg, max_deg)
sector_stats(ranges, angles, sector_deg) -> list[dict]

# local_planner/core/wall.py
wall_distance(ranges, angles, side, theta_deg, lookahead, window_deg, max_dist) -> (dist, alpha)
front_distance(ranges, angles, window_deg) -> float
center_error(d_left, d_right, half_width) -> float
corridor_heading(alpha_left, alpha_right) -> float   # 왼쪽 +, 벽이 없으면 nan
plan_walls(ranges, angles, p) -> (valid, xs, ys, clearance)  # 위 함수들을 조립

# local_planner/core/gap.py
preprocess(ranges, angles, max_range, window) -> ranges
safety_bubble(ranges, angles, radius) -> ranges
disparity_extend(ranges, angles, threshold, half_width) -> ranges
find_max_gap(ranges) -> (start, end)
best_point(ranges, start, end, depth_ratio) -> idx
plan_gap(ranges, angles, p) -> (valid, xs, ys, clearance)    # 위 함수들을 조립

# control/core/tracking.py
class PID: step(error, dt) -> float
speed_from_front(front_dist, min_speed, max_speed, slow_dist, fast_dist) -> float
speed_from_steer(steer, table) -> float
pure_pursuit_steer(x, y, wheelbase, max_dist) -> float
track(valid, xs, ys, clearance, pid, dt, p) -> (steer, speed) # 위 함수들을 조립

# control/core/lane_ctrl.py
select_path(classic, model, params) -> (xs, ys, source) | None
pure_pursuit(xs, ys, lookahead, wheelbase, max_steer) -> float

# mode_manager/core/manager.py
limit_speed(previous, target, min_speed, max_accel, max_decel, dt) -> float

# mode_manager/core/aeb.py
path_ttc(ranges, angles, speed, curvature, half_width, lidar_x, margin) -> float  # 지금 조향의 원호 안 점만

# mode_manager/core/recover.py
free_side(ranges, angles, side_deg) -> +1.0 (왼쪽) | -1.0 (오른쪽)
rear_blocked(ranges, angles, rear_x, half_width) -> bool
```

## 처음 계획([docs/archive/plan_2026-11-08.md](archive/plan_2026-11-08.md) 9.3절)에서 바뀐 것

구축과 검증 중에 고쳤다. 왜 바꿨는지가 다음에 같은 실수를 막는다.

| 바뀐 것 | 이유 |
| --- | --- |
| `normalize_scan` 에 `range_min`, `range_max` 추가 | TEA 드라이버가 무효 빔을 0.0으로 낸다. 드라이버 소스에서 `invalid_range_is_inf` 는 선언만 있고 쓰이지 않는다. |
| `wall_distance` 에 `window_deg`, `max_dist` 추가 | 빔 하나만 믿으면 드롭아웃에 벽을 잃는다. 코너에서는 먼 빔으로 삼각법을 돌려 엉뚱한 거리가 나왔다. |
| `front_distance` 추가, `follow_walls` 에 코너 판단 추가 | 반시계 트랙의 좌회전 코너에서 "남은 벽만 따라가기"는 바깥 벽을 따라 코너 정면으로 직진한다. |
| `center_error` 에 `half_width` 추가 | 한쪽 벽만 보일 때 유지할 거리가 필요하다. |
| `best_point` 에 `depth_ratio` 추가 | 코드에 숫자를 쓰지 않기 위해서다. |
| `speed_from_front` 추가 | 계획서의 "전방 거리를 속도로 바꾼다"에 해당하는 함수가 없었다. |
| `/image_raw` → `/flir_camera/image_raw` | 드라이버는 `<노드 이름>/image_raw` 로 발행한다. |
| `/odom` 추가 | TTC에는 실제 속도가 필요하다. odom이 끊기면 명령 속도로 대신한다. |
| `/teleop`, `/ackermann_cmd` 명시 | ackermann_mux의 실제 입출력이다. |
| gap의 `preprocess`: NaN을 0이 아니라 보간 | 0(막힘)으로 두면 드롭아웃 한 빔이 틈을 쪼개고, 정면이 먼 통로가 막혀 보인다. |
| gap의 `window` 5 → 3, `disparity_threshold` 0.3 → 0.2 | 이동평균이 경계를 번지게 해서, 1.29 m 점프도 disparity로 잡히지 않았다. |
| `lane_follow` 에 `lost_hold_s`, `lost_speed` 추가 | 차선을 잃자마자 서면 화면이 그대로라 복구되지 않고, 테이프 끝과 파이프 시작 사이의 틈도 넘지 못한다. |
| 차선 오차(`lateral_error`, `heading_error`) → waypoint (`x[]`, `y[]`) | 미션 계획서(11/15)가 IRCV 3주차의 IPM → waypoint → pure pursuit 를 쓰기로 했다. 이미지 픽셀 폭으로 거리를 환산하던 방식은 카메라가 숙여져 있으면 맞지 않는다. |
| `lane_model` 노드와 `/lane_bev`, `/lane_waypoints_model` 추가 | 학습 모델을 얹되, 죽어도 고전 경로로 완주하도록 노드를 나눴다. |
| 모노 카메라 분기 삭제 | 카메라가 컬러(BFS-U3-23S3C-C)로 확정됐다. |
| `mode_manager` 의 `publish_rate_hz` → `watchdog_rate_hz`, `republish_after_s` | 50 Hz 타이머로 내면 스캔 뒤 평균 10 ms 를 기다린다. 명령이 오면 바로 내고 타이머는 끊김 감시만 한다 (2026-11-26). |
| `mode_manager` 에 `min_speed`, `max_accel`, `max_decel` 추가 | 3300 kV 모터의 가속 한계 안에서 명령하고, 저속에서 모터가 떨지 않게 한다. |
| `motor_a/b.yaml` → `motor_3300/4100.yaml` | 3300 kV 로 확정됐다. 4100 kV 는 비교용으로 남긴다. |
| `mount.yaml` 을 판 위치(실측) + 판 위 센서 위치(도면)로 분리 | 도면에서 온 값과 차에서 잴 값을 섞지 않기 위해서다. docs/hardware.md 참고. |
| `ROS_DOMAIN_ID=2` 고정 | 같은 네트워크의 다른 팀과 토픽이 섞이면 다른 팀의 `/drive` 가 우리 차로 들어올 수 있다. |
| gap·wall 을 local_planner(계획)와 control(추종)으로 분리, `/path_wall`, `/path_gap`, `LocalPath` 추가 (2026-12-02) | 한 함수가 목표점 선택부터 PID·속도까지 다 해서, 계획과 제어를 따로 고치거나 시험할 수 없었다. 차선과 같은 "경로 → 추종" 구조로 맞췄다. |
| wall 목표점을 통로 방향(`corridor_heading`)으로 돌림, `heading_gain`·`max_heading_deg` 추가 (2026-12-02) | 목표점이 항상 정면 0.77 m 라서 꺾임 앞에서 조향이 3° 밖에 안 나왔다. autolab 시뮬 오른쪽 통로 꺾임에서 매번 바깥 덕트에 붙어 AEB 로 섰다. |
| AEB TTC 를 `min_ttc`(정면 ±30° 모든 점, 직진 가정)에서 `path_ttc`(지금 조향의 원호, 반폭 `ttc_half_width` 안의 점)로 (2026-12-02) | 옆으로 지나칠 박스와 꺾인 벽 모서리에 매 바퀴 AEB 가 걸렸다. `mode_manager` 에 `ttc_half_width`, `wheelbase`, `lidar_x` 추가 |
| gap·wall 의 기본 추종을 pure pursuit 로, control 에서 `lidar_x` 제거 (2026-12-02) | 목표점이 후륜축 기준이면 추종은 센서 위치를 몰라도 된다. 벽 PID 는 `steer_mode: pid` 로 남겼다. |
| `mode_manager` 에 `speed_lead`, `steer_guard_s`, `steer_guard_step_deg` 추가, AEB 해제를 원호로 (2026-12-03 밤) | 1203_1726 fast: 폭 1 m 덕트를 2.5 m/s 로 가다 조향 몇 도에 AEB 3번, 명령이 실제 속도보다 2.5 m/s 앞서 있었다. 1203_1727: 코너 안쪽·박스 옆에서 AEB 10번, 다 몇 도 덜 꺾으면 비어 있었다. bag 리플레이로 AEB 13 → 2 (남은 2번은 다 막힌 코너라 후진이 필요하다) |
| `dwa_planner` 노드, `/path_dwa`, `/dwa_state` 추가, launch 에 `planner`, `course` 인자 (2026-12-03, 라이다) | 1201_2025 에서 바깥이 움푹 넓어진 오른쪽 코너의 박스 쪽으로 들어가 오른쪽 13° 로 못 빠져나왔다. gap 은 "가장 깊은 틈"을 고르고 그리로 갈 수 있는지는 보지 않는다. DWA 는 실제로 그릴 수 있는 원호(왼쪽 20°/오른쪽 13°)만 고르고, 코스 기억이 출구 방향을 알려 준다. 기본값(`planner:=wall_gap`)은 예전과 같다. |
| `dwa_planner` 가 fast 에서 계획 속도를 `/path_dwa` 의 clearance 로 보냄, `/dwa_state` 에 `v_plan`, `corner` (2026-12-08, 라이다) | 조향 21° 를 2 m/s 로 꺾으면 옆 가속도 4.8 m/s² 라 미끄러진다. 추종 노드는 조향 표와 정면 거리만 보고 다음 코너·좁은 틈은 모른다. LocalPath 에 속도 칸을 더하는 대신 clearance 로 보내 메시지와 추종 노드는 그대로 둔다. 개인 repo 시뮬 박스 없음 2.0 m/s: 4/20 → 20/20. |
| `/dwa_state` 에 `raw`, `by` 추가, fast 에서 gap_follow 속도 규칙을 wall_follow 와 같게 (2026-12-11, 라이다) | TODO week15 2·3. 계획 속도가 1.0 ↔ 3.1 로 깜빡인 원인 항목을 나누고, GAP 에서 다른 규칙으로 읽혀 0.8~1.1 m/s 로 떨어지던 것. |
| `/course_remaining` 추가, mode_manager 가 덕트 출구에서만 차선을 빨리 믿음 (2026-12-08, 총괄) | 덕트를 되돌려 놓으려고 붙인 노란 5 cm 마커가 차선으로 잡혀 덕트 안에서도 차선이 14~18 % 유효였다. 그래서 "양쪽 벽 없음"을 기다리느라 출구 우회전에서 LANE 이 늦었다. 1203_2108·2111 리플레이: 남은 거리 2.5 m 이하 + 연속 3 이면 덕트 안 오진입 0, 0.1~0.9 s 빨리 LANE |
