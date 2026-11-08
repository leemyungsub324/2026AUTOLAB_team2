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
| `LaneState.lateral_error` | 차가 차선 중심보다 **왼쪽**이면 + (m) |
| `LaneState.heading_error` | 차가 차선 방향보다 반시계로 돌아 있으면 + (rad) |
| `center_error` 반환값 | 차가 통로 중앙보다 **오른쪽**이면 + (m) |

`lateral_error` 와 `center_error` 는 "오른쪽/왼쪽"의 부호가 서로 반대다. 그래서 조향 식도 다르다.
- 벽: `steer = +PID(center_error)`
- 차선: `steer = -(k_lateral × lateral_error + k_heading × heading_error)`

## 토픽

| 토픽 | 타입 | 발행 → 구독 | QoS |
| --- | --- | --- | --- |
| `/scan` | sensor_msgs/LaserScan | ydlidar_ros2_driver → scan_filter | best-effort |
| `/scan_filtered` | sensor_msgs/LaserScan | scan_filter → wall_follow, gap_follow, mode_manager | best-effort |
| `/flir_camera/image_raw` | sensor_msgs/Image | spinnaker_camera_driver → lane_detector | RELIABLE |
| `/lane_state` | msgs/LaneState | lane_detector → lane_follow, mode_manager | 기본 |
| `/drive_wall`, `/drive_gap`, `/drive_lane` | ackermann_msgs/AckermannDriveStamped | 각 제어기 → mode_manager | 기본 |
| `/drive` | ackermann_msgs/AckermannDriveStamped | mode_manager → ackermann_mux | 기본 |
| `/teleop` | ackermann_msgs/AckermannDriveStamped | joy_teleop → ackermann_mux | 기본 |
| `/ackermann_cmd` | ackermann_msgs/AckermannDriveStamped | ackermann_mux → ackermann_to_vesc | 기본 |
| `/odom` | nav_msgs/Odometry | vesc_to_odom → mode_manager (AEB 속도) | 기본 |
| `/mode` | std_msgs/String | mode_manager → 디버깅, rosbag | 기본 |

`lane_detector` 코드에서는 `/image_raw` 를 구독하고, launch가 `/flir_camera/image_raw` 로 연결한다.
시뮬레이터나 다른 카메라는 `image_topic:=` 인자로 바꾼다.

QoS가 맞지 않으면 메시지가 조용히 안 온다.
- 스캔은 드라이버가 best-effort로 내므로 구독도 `qos_profile_sensor_data` 를 쓴다.
- 이미지는 RELIABLE이다. 큰 메시지를 best-effort로 받으면 프레임이 뭉텅이로 빠진다.
  (실측, 0.77 MB 30 Hz: best-effort 최대 간격 0.30초, RELIABLE 0.045초)

## 메시지

`msgs/LaneState.msg`

```text
std_msgs/Header header
bool    valid            # 차선을 발견했는가
float32 lateral_error    # m, 차선 중심 대비 차량 위치, 왼쪽 +
float32 heading_error    # rad, 차선 방향 대비 차량 방향, 반시계 +
uint8   num_lines        # 0, 1, 2 (보이는 테이프 선 수)
```

## core 함수

numpy 배열 입출력, rclpy import 없음. 자세한 설명은 각 함수의 docstring에 있다.

```python
# perception/core/scan_utils.py
normalize_scan(ranges, angle_min, angle_inc, yaw_offset, flip, range_min, range_max) -> (ranges, angles)
crop_fov(ranges, angles, fov_deg) -> (ranges, angles)
cluster_scan(ranges, angles, break_dist, break_ratio) -> list[Cluster]   # Cluster: idx_start, idx_end, points(N,2), length
find_obstacles(clusters, corridor_width, d_obs, max_obstacle_len) -> list[Cluster]

# perception/core/lane.py
lane_mask(img, params) -> mask
lane_error(mask, params) -> (lateral_error, heading_error, valid, num_lines)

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
lane_steer(lateral_error, heading_error, params) -> float
```

## 계획서 9.3 초안에서 바뀐 것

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
| `ROS_DOMAIN_ID=2` 고정 | 같은 네트워크의 다른 팀과 토픽이 섞이면 다른 팀의 `/drive` 가 우리 차로 들어올 수 있다. |
