"""스캔에서 모드 판단 재료를 뽑는다. rclpy import 금지."""
import numpy as np

from mode_manager.core.fsm import Observation
from perception.core.scan_utils import cluster_scan, find_obstacles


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


def observe(ranges, angles, grid_alive, p):
    """FSM에 넣을 Observation을 만든다. ranges 는 실제 LiDAR(/scan_filtered). p는 ManagerParams."""
    clusters = cluster_scan(ranges, angles, p.break_dist, p.break_ratio)
    return Observation(
        obstacle_ahead=bool(
            find_obstacles(clusters, p.corridor_width, p.d_obs, p.max_obstacle_len)),
        obstacle_alongside=obstacle_alongside(
            clusters, p.alongside_x_behind, p.alongside_x_ahead,
            p.alongside_half_width, p.max_obstacle_len),
        grid_alive=grid_alive,
    )
