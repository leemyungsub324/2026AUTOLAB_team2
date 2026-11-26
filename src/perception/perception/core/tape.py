"""BEV에서 노란 테이프를 찾아 지면 점으로 만든다. rclpy import 금지.

local_grid 가 이 점을 가상 벽으로 쓴다. 차선 중심선(lane.py, 카메라 담당)과는 별개다.
- lane.py: 테이프 두 줄 → 중심선 waypoint (LANE 모드 백업 경로)
- tape.py: 테이프 픽셀 → 벽 점 (WALL, GAP 모드가 /scan_int 로 본다)

높이가 있는 노란 물체(A형 안내판, 주황 콘)도 HSV 범위에 걸린다. IPM은 모든 것이 바닥에
있다고 가정하므로 서 있는 물체는 BEV에서 카메라 반대쪽으로 길고 넓게 번진다. 두 단계로 거른다.
1. 여기서: 너무 두꺼운 덩어리를 지운다 (drop_wide_blobs).
2. local_grid 에서: 덩어리의 가장 가까운 점에 LiDAR 점이 있으면 지운다 (서 있는 물체는 LiDAR에도 맞는다).
   그래서 점마다 덩어리 번호를 같이 넘긴다.
"""
from dataclasses import dataclass
from typing import List

import cv2
import numpy as np

from perception.core.camera import grid_to_ground


@dataclass(frozen=True)
class TapeParams:
    """lane_detector 노드의 테이프 점 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    tape_hsv_low: List[int]    # [H, S, V]. OpenCV H 는 0~179
    tape_hsv_high: List[int]
    tape_open_px: int          # 잡음 제거 opening 커널 크기 (px). 1 이면 안 한다
    tape_min_area_px: int      # 이보다 작은 덩어리는 잡음
    tape_max_width_m: float    # 덩어리 두께가 이보다 크면 서 있는 물체로 본다
    tape_point_step_m: float   # 점 간격. local_grid 해상도와 같게 두면 충분하다


def yellow_mask(bev, low, high, open_px):
    """HSV 범위 안의 픽셀을 255로 만든다.

    Args:
        bev: (H, W, 3) BGR uint8. 카메라가 못 보는 곳은 검정(0)이고 V=0 이라 걸리지 않는다.
        low, high: [H, S, V]
        open_px: opening 커널 크기. 1 이하면 생략

    Returns:
        (H, W) uint8, 0 또는 255
    """
    hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
    if open_px > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((open_px, open_px), np.uint8))
    return mask


def label_tape_blobs(mask, min_area_px, max_width_px):
    """마스크를 덩어리로 나누고 테이프가 아닌 덩어리를 지운다.

    - 면적 < min_area_px: 잡음
    - 두께 > max_width_px: 서 있는 물체가 번진 것. 두께 = 2 × (덩어리 안 거리변환의 최댓값)

    Returns:
        (H, W) int32. 0 = 배경, 1.. = 남은 덩어리 번호 (연속이 아닐 수 있다)
    """
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        return np.zeros(mask.shape, np.int32)
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 3)
    thickness = np.zeros(n)
    np.maximum.at(thickness, labels.ravel(), dist.ravel())
    thickness *= 2.0
    keep = (stats[:, cv2.CC_STAT_AREA] >= min_area_px) & (thickness <= max_width_px)
    keep[0] = False
    return np.where(keep[labels], labels, 0).astype(np.int32)


def blob_points(labels, x_range, y_range, res, step_m):
    """덩어리 픽셀을 지면 점으로 바꾼다. step_m 격자마다 한 점만 남긴다.

    Returns:
        (points (N, 2) [x, y] m 후륜축 기준, blob_ids (N,) int)
    """
    rows, cols = np.nonzero(labels)
    if rows.size == 0:
        return np.empty((0, 2)), np.empty(0, dtype=np.int32)
    stride = max(int(round(step_m / res)), 1)
    keys = (rows // stride) * (labels.shape[1] // stride + 1) + cols // stride
    _, first = np.unique(keys, return_index=True)
    rows, cols = rows[first], cols[first]
    return grid_to_ground(rows, cols, x_range, y_range, res), labels[rows, cols]


def tape_points(bev, x_range, y_range, res, p):
    """BEV 한 장 → (테이프 지면 점, 덩어리 번호). 위 함수들을 순서대로 부르는 조립 함수다."""
    mask = yellow_mask(bev, p.tape_hsv_low, p.tape_hsv_high, p.tape_open_px)
    labels = label_tape_blobs(mask, p.tape_min_area_px, p.tape_max_width_m / res)
    return blob_points(labels, x_range, y_range, res, p.tape_point_step_m)
