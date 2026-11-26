"""측위 품질: 지금 스캔이 지도의 벽과 얼마나 겹치는가. rclpy import 금지.

Cartographer 는 스캔 매칭 점수를 토픽으로 내지 않는다. 그래서 결과(map → base_link)를 직접 검사한다.
지금 위치가 맞으면 LiDAR 점은 지도의 벽 칸 위에 떨어진다. 틀어지면 빈 칸에 떨어진다.

    품질 = (벽 칸에서 tol_m 안에 떨어진 점 수) / (range_max_m 안의 유효 점 수)

차선 구간은 근처에 벽이 없어 점 대부분이 먼 배경(방 안 물건)에 맞는다. 매핑 때도 있던 물건이면
지도에 있으므로 품질이 유지되고, 사람·가방처럼 새로 생긴 물건만큼 떨어진다.
그래서 range_max_m 로 먼 점을 빼고 본다.
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class LocQualityParams:
    """loc_quality 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    map_frame: str      # map
    base_frame: str     # base_link (시뮬레이터: ego_racecar/base_link)
    range_max_m: float  # 이보다 먼 점은 세지 않는다
    tol_m: float        # 벽 칸에서 이 거리 안이면 맞은 것으로 본다


@dataclass(frozen=True)
class GlobalPathParams:
    """global_path 노드 파라미터."""

    raceline_csv: str   # plan_raceline 결과. 레포 루트 기준 또는 절대 경로
    frame_id: str       # map


def wall_mask(occupied, tol_px):
    """벽 칸을 tol_px 만큼 넓힌 마스크. 지도를 받을 때 한 번 만든다."""
    occ = occupied.astype(np.uint8)
    if tol_px > 0:
        k = 2 * tol_px + 1
        occ = cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    return occ.astype(bool)


def scan_to_map(ranges, angles, laser_pose, range_max):
    """스캔 → map 좌표 점. laser_pose = map 에서의 LiDAR (x, y, yaw). range_max 밖과 NaN 은 뺀다."""
    ok = np.isfinite(ranges) & (ranges <= range_max)
    r, a = ranges[ok], angles[ok] + laser_pose[2]
    return np.column_stack([laser_pose[0] + r * np.cos(a), laser_pose[1] + r * np.sin(a)])


def overlap_ratio(points, walls, origin, res):
    """map 좌표 점 중 벽 마스크 위에 떨어진 비율. 점이 없으면 nan.

    walls 는 OccupancyGrid 순서다: 행 0 이 origin 의 y (아래쪽), 열 0 이 origin 의 x.
    """
    if len(points) == 0:
        return float('nan')
    cols = np.floor((points[:, 0] - origin[0]) / res).astype(int)
    rows = np.floor((points[:, 1] - origin[1]) / res).astype(int)
    inside = (rows >= 0) & (rows < walls.shape[0]) & (cols >= 0) & (cols < walls.shape[1])
    hits = np.zeros(len(points), dtype=bool)
    hits[inside] = walls[rows[inside], cols[inside]]
    return float(hits.mean())
