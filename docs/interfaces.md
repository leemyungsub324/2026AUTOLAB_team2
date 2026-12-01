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
| `center_error` 반환값 | 차가 통로 중앙보다 **오른쪽**이면 + (m) |

조향 식
- 벽: `steer = +PID(center_error)`
- 차선: 목표 waypoint 가 왼쪽(y +)이면 왼쪽(+)으로 꺾는다. `steer = atan(wheelbase × 2y / L²)`

## 토픽

| 토픽 | 타입 | 발행 → 구독 | QoS |
| --- | --- | --- | --- |
| `/scan` | sensor_msgs/LaserScan | ydlidar_ros2_driver → scan_filter | best-effort |
| `/scan_filtered` | sensor_msgs/LaserScan | scan_filter → local_grid, mode_manager(AEB, 장애물) | best-effort |
| `/tape_points` | sensor_msgs/PointCloud2 (x, y, z=0, blob) | lane_detector → local_grid. base_link, 영상 stamp. 테이프 없어도 매 프레임 | 기본 |
| `/scan_int` | sensor_msgs/LaserScan | local_grid → wall_follow, gap_follow (launch remap), mode_manager(생존 확인, 차선 감시). 360°, `/scan_filtered` 와 같은 frame·각도 간격, 무효 NaN | best-effort |
| `/local_grid` | nav_msgs/OccupancyGrid | local_grid → rviz. base_link 중심 6 m, 5 cm. 테이프 100, LiDAR 50. 구독자 있을 때만 | 기본 |
| `/flir_camera/image_raw` | sensor_msgs/Image | spinnaker_camera_driver → lane_detector | RELIABLE |
| `/lane_bev` | sensor_msgs/Image (bgr8) | lane_detector → lane_model, rviz | RELIABLE |
| `/lane_state` | msgs/LaneState | lane_detector(고전 검출) → lane_follow | 기본 |
| `/lane_waypoints_model` | msgs/LaneState | lane_model(학습 모델) → lane_follow, mode_manager(차선 감시) | 기본 |
| `/drive_wall`, `/drive_gap`, `/drive_lane` | ackermann_msgs/AckermannDriveStamped | 각 제어기 → mode_manager | 기본 |
| `/drive` | ackermann_msgs/AckermannDriveStamped | mode_manager → ackermann_mux | 기본 |
| `/teleop` | ackermann_msgs/AckermannDriveStamped | joy_teleop → ackermann_mux | 기본 |
| `/ackermann_cmd` | ackermann_msgs/AckermannDriveStamped | ackermann_mux → ackermann_to_vesc | 기본 |
| `/odom` | nav_msgs/Odometry | vesc_to_odom → mode_manager (AEB 속도) | 기본. 부호: 전진하면 `twist.linear.x` +, 왼쪽(반시계)으로 돌면 `twist.angular.z` + (REP-103) |
| `/mode` | std_msgs/String | mode_manager → 디버깅, rosbag | 기본 |
| `/lane_dev` | std_msgs/Float32 | mode_manager → rosbag, 그래프. 통로 가운데(`/scan_int`)와 모델 차선 가운데의 편차 중앙값 (m). 판단 불가면 NaN. `monitor_enable: false` 면 내지 않는다 | 기본 |

차선 구간의 흐름은 다음과 같다. 고전 검출이 심판이고 모델은 그 위에 얹는다.

```text
/flir_camera/image_raw → lane_detector ─ /lane_state ────────────────────────┐
                              └ /lane_bev → lane_model ─ /lane_waypoints_model ┴→ lane_follow → /drive_lane
```

- `lane_detector` 가 왜곡 보정과 IPM을 한 번에 해서 BEV를 만든다. IPM은 여기서만 한다.
- `feat/reactive` 에서 LANE 은 백업이다. `mode_manager` 는 `/scan_int` 가 `grid_timeout_s` 넘게 끊기면 LANE 으로 간다. 차선 구간도 평소에는 테이프를 벽으로 바꾼 `/scan_int` 위의 WALL 로 달린다.
- `lane_follow` 는 모델 출력이 신선하고 고전 waypoint 와 `max_model_dev_m` 이내로 맞을 때만 모델을 따른다.
  `lane_model` 이 없거나 죽으면 고전 경로로 달린다. 고전이 차선을 못 찾으면 모델만으로는 달리지 않는다.
- `/lane_bev` 는 구독자가 있을 때만 발행한다.

`lane_detector` 코드에서는 `/image_raw` 를 구독하고, launch가 `/flir_camera/image_raw` 로 연결한다.
시뮬레이터나 다른 카메라는 `image_topic:=` 인자로 바꾼다.

**AEB는 실제 LiDAR(`/scan_filtered`)만 본다.** 카메라 테이프를 벽으로 바꾼 가상 스캔으로는 급정거하지 않는다.
테이프는 넘어가도 차가 부서지지 않지만, 테이프 앞에서 급정거하면 완주를 못 한다. `mode_manager` 는 이 토픽을
코드에 고정해 두고(`AEB_SCAN_TOPIC`), `test_publish_on_command.py` 가 검사한다.

**차선 감시자는 속도 상한만 낮추고 STOP 을 내지 않는다.** 조향도 바꾸지 않는다. `/scan_int` 의 통로 가운데와
`/lane_waypoints_model` 의 차선 가운데가 `monitor_dev_m` 넘게 계속 어긋나면 속도를 `monitor_speed_cap` 으로 묶는다.
모델이 없거나 오래되면 판단 불가(NaN)로 두고 아무것도 하지 않는다. 자세한 것은 [lane_monitor.md](lane_monitor.md).
lane_follow 의 모델 사용(`use_model`)과는 별개다.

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

# perception/core/tape.py  (테이프 → 벽 점. lane.py 와 별개)
yellow_mask(bev, low, high, open_px) -> mask
label_tape_blobs(mask, min_area_px, max_width_px) -> labels   # 두꺼운 덩어리(서 있는 물체) 제거
blob_points(labels, x_range, y_range, res, step_m) -> (points, blob_ids)
tape_points(bev, x_range, y_range, res, p) -> (points, blob_ids)

# local_grid/core/grid.py
to_world(points, pose), to_car(points, pose), unmirror_pose(pose)
class OdomHistory: add(t, pose), at(t) -> (pose, travel)
class StampAligner: capture_time(stamp, arrival) -> t                # 카메라 시계 차이 제거
class PointMemory: add(world_xy, kind, t, travel), forget(...)
drop_lidar_backed(tape_xy, blob_ids, lidar_xy, radius) -> keep
polar_ranges(points, origin, angle_min, angle_inc, n, cell, range_max) -> ranges
to_angle_grid(ranges, angles, angle_min, angle_inc, n) -> ranges
merge_scan(lidar_now, lidar_memory, tape) -> ranges
class LocalGrid: add_odom, add_lidar, add_tape, scan(...) -> ranges, grid(now)

# perception/core/scan_stats.py
valid_span_deg(ranges, angles) -> (min_deg, max_deg)
sector_stats(ranges, angles, sector_deg) -> list[dict]

# control/core/wall.py
wall_distance(ranges, angles, side, theta_deg, lookahead, window_deg, max_dist) -> (dist, alpha)
front_distance(ranges, angles, window_deg) -> float
center_error(d_left, d_right, half_width) -> float
class PID: step(error, dt) -> float
speed_from_steer(steer, table) -> float
follow_walls(ranges, angles, pid, dt, p) -> (steer, speed)   # 위 함수들을 조립

# control/core/gap.py
preprocess(ranges, angles, max_range, window) -> ranges
safety_bubble(ranges, angles, radius) -> ranges
disparity_extend(ranges, angles, threshold, half_width) -> ranges
find_max_gap(ranges) -> (start, end)
best_point(ranges, start, end, depth_ratio) -> idx
speed_from_front(front_dist, min_speed, max_speed, slow_dist, fast_dist) -> float
follow_gap(ranges, angles, p) -> (steer, speed)              # 위 함수들을 조립

# control/core/lane_ctrl.py
select_path(classic, model, params) -> (xs, ys, source) | None
pure_pursuit(xs, ys, lookahead, wheelbase, max_steer) -> float

# mode_manager/core/manager.py
limit_speed(previous, target, min_speed, max_accel, max_decel, dt) -> float

# mode_manager/core/lane_monitor.py  (차선 감시. 속도 상한만, STOP 없음)
scan_to_base(ranges, angles, laser_xy) -> (N, 2)                   # 후륜축 기준, NaN 빔 제외
corridor_centers(points, xs, band_m, min_width_m, max_width_m) -> (len(xs),)  # y 중심, 못 구하면 NaN
path_y_at(xs_path, ys_path, xs) -> (len(xs),)                       # 선형 보간, 범위 밖 NaN
lane_deviation(centers, model_y, min_valid) -> float                # |차| 중앙값 (m) 또는 NaN
monitor_deviation(ranges, angles, laser_xy, path_xs, path_ys, p) -> float   # 위 함수들을 조립
class MonitorLatch: step(dev, suppressed, now) -> capped
```

## 처음 계획([docs/plan_2026-11-08.md](plan_2026-11-08.md) 9.3절)에서 바뀐 것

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
| mode_manager 에 차선 감시(`/lane_waypoints_model` 구독, `/scan_int` 내용 사용, `/lane_dev`, `monitor_*`) 추가 | 서로 다른 원리(LiDAR + HSV 테이프, 학습 모델)로 본 가운데가 계속 어긋나면 HSV 오검출이나 local_grid 기억이 틀린 것이다. 모델이 실차 검증 전이라 속도만 낮춘다. |
| 모노 카메라 분기 삭제 | 카메라가 컬러(BFS-U3-23S3C-C)로 확정됐다. |
| `mode_manager` 의 `publish_rate_hz` → `watchdog_rate_hz`, `republish_after_s` | 50 Hz 타이머로 내면 스캔 뒤 평균 10 ms 를 기다린다. 명령이 오면 바로 내고 타이머는 끊김 감시만 한다 (2026-11-26). |
| `/scan_int`, `/tape_points`, `/local_grid` 추가, WALL·GAP 이 `/scan_int` 를 본다 (feat/reactive) | 차선 구간 1/4 을 따로 달리지 않고, 테이프를 벽으로 바꿔 전 구간을 wall follow 하나로 달린다. 모드 전환 경계가 없어진다. |
| mode_manager: 옆 벽 판정(`wall_*`)과 `/lane_state` 구독 삭제, `n_lane`/`n_walls` → `n_grid_lost`/`n_grid_back` (feat/reactive) | LANE 진입 조건이 "벽 없음 + 차선 보임" 에서 "`/scan_int` 끊김" 으로 바뀌었다. |
| `lane_width_m` 1.75 → 1.2, `waypoint_dists_m` 그대로 (feat/reactive) | 시연 차선 폭 1.2 m 확정 (11/26). 1.2 m 에서 양쪽 테이프가 0.88 m 부터 보여 1.0 m 시작이 그대로 맞다. 그래서 모델을 다시 학습하지 않아도 된다. |
| `mode_manager` 에 `min_speed`, `max_accel`, `max_decel` 추가 | 3300 kV 모터의 가속 한계 안에서 명령하고, 저속에서 모터가 떨지 않게 한다. |
| `motor_a/b.yaml` → `motor_3300/4100.yaml` | 3300 kV 로 확정됐다. 4100 kV 는 비교용으로 남긴다. |
| `mount.yaml` 을 판 위치(실측) + 판 위 센서 위치(도면)로 분리 | 도면에서 온 값과 차에서 잴 값을 섞지 않기 위해서다. docs/hardware.md 참고. |
| `ROS_DOMAIN_ID=2` 고정 | 같은 네트워크의 다른 팀과 토픽이 섞이면 다른 팀의 `/drive` 가 우리 차로 들어올 수 있다. |
