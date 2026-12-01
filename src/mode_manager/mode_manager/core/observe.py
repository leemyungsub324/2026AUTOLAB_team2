"""스캔에서 모드 판단 재료를 뽑는다. rclpy import 금지."""
import numpy as np

from mode_manager.core.fsm import Observation
from perception.core.scan_utils import cluster_scan, find_obstacles


def side_wall_visible(ranges, angles, side, window_deg, max_dist, min_ratio, min_valid_ratio):
    """차 옆에 벽이 있는지 본다.

    옆 방향(왼쪽 +90°, 오른쪽 -90°) 중심으로 전체 window_deg 안의 빔을 본다.
    - 유효 빔(NaN 이 아닌 빔)이 min_valid_ratio 미만이면 판단할 재료가 없으므로 벽이 없다고 본다.
    - 그렇지 않으면 유효 빔 중 max_dist 이내의 점이 min_ratio 이상일 때 벽이 있다고 본다.

    NaN 을 "벽 없음"으로 세지 않는다. 검은 덕트 벽은 빔의 절반 이상이 NaN 이라
    (1201 bag 들의 측면 유효율 0.2~0.6) 전체 빔으로 나누면 바로 옆의 벽도 놓친다.
    """
    center = np.pi / 2.0 if side == 'left' else -np.pi / 2.0
    in_window = np.abs(angles - center) <= np.radians(window_deg) / 2.0
    if not np.any(in_window):
        return False
    window = ranges[in_window]
    finite = np.isfinite(window)
    if np.mean(finite) < min_valid_ratio:
        return False
    return bool(np.mean(window[finite] <= max_dist) >= min_ratio)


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
            ranges, angles, 'left', p.wall_window_deg, p.wall_max_dist, p.wall_min_ratio,
            p.wall_min_valid_ratio),
        right_wall=side_wall_visible(
            ranges, angles, 'right', p.wall_window_deg, p.wall_max_dist, p.wall_min_ratio,
            p.wall_min_valid_ratio),
        lane_valid=lane_valid,
    )
