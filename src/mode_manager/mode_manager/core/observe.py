"""스캔에서 모드 판단 재료를 뽑는다. rclpy import 금지."""
import numpy as np

from mode_manager.core.fsm import Observation
from perception.core.scan_utils import cluster_scan, find_obstacles


def side_wall_visible(ranges, angles, side, window_deg, max_dist, min_ratio):
    """차 옆에 벽이 있는지 본다.

    옆 방향(왼쪽 +90°, 오른쪽 -90°) 중심으로 전체 window_deg 안의 빔 중,
    max_dist 이내의 점이 min_ratio 이상이면 벽이 있다고 본다.
    """
    center = np.pi / 2.0 if side == 'left' else -np.pi / 2.0
    in_window = np.abs(angles - center) <= np.radians(window_deg) / 2.0
    if not np.any(in_window):
        return False
    with np.errstate(invalid='ignore'):
        near = ranges[in_window] <= max_dist
    return bool(np.mean(near) >= min_ratio)


def walls_ahead(ranges, angles, min_deg, max_deg, max_dist):
    """앞쪽 왼쪽 [min_deg, max_deg] 과 오른쪽 [-max_deg, -min_deg] 양쪽에 max_dist 이내의 점이 있는가.

    덕트 입구에서는 두 덕트 끝이 앞 왼쪽과 앞 오른쪽에 보인다. 열린 차선 구간에서는 한쪽 이상이 비어 있다.
    """
    deg = np.degrees(angles)
    with np.errstate(invalid='ignore'):
        near = np.isfinite(ranges) & (ranges <= max_dist)
    left = near & (deg >= min_deg) & (deg <= max_deg)
    right = near & (deg <= -min_deg) & (deg >= -max_deg)
    return bool(np.any(left) and np.any(right))


def obstacle_alongside(clusters, x_behind, x_ahead, half_width, max_len):
    """짧은 클러스터(장애물)가 아직 차 옆에 있는지 본다.

    검사 영역은 차 기준 x_behind <= x <= x_ahead, |y| <= half_width 인 상자다.
    """
    for cluster in clusters:
        if cluster.length > max_len:
            continue
        x, y = cluster.points[:, 0], cluster.points[:, 1]
        if np.any((x >= x_behind) & (x <= x_ahead) & (np.abs(y) <= half_width)):
            return True
    return False


def observe(ranges, angles, lane_valid, p):
    """FSM에 넣을 Observation을 만든다. p는 ManagerParams."""
    clusters = cluster_scan(ranges, angles, p.break_dist, p.break_ratio)
    return Observation(
        obstacle_ahead=bool(
            find_obstacles(clusters, p.corridor_width, p.d_obs, p.max_obstacle_len)),
        obstacle_alongside=obstacle_alongside(
            clusters, p.alongside_x_behind, p.alongside_x_ahead,
            p.alongside_half_width, p.max_obstacle_len),
        left_wall=side_wall_visible(
            ranges, angles, 'left', p.wall_window_deg, p.wall_max_dist, p.wall_min_ratio),
        right_wall=side_wall_visible(
            ranges, angles, 'right', p.wall_window_deg, p.wall_max_dist, p.wall_min_ratio),
        lane_valid=lane_valid,
        walls_ahead=walls_ahead(
            ranges, angles, p.ahead_min_deg, p.ahead_max_deg, p.ahead_max_dist),
    )
