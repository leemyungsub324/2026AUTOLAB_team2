"""고전 차선 검출: BEV → 노란 테이프 마스크 → 중심선 → waypoint. rclpy import 금지. (담당: 카메라)

IRCV 3주차의 자동 라벨러(`camsim/real.py` 의 lane_mask, group_lanes, centerline_points,
waypoint_along)와 같은 일을 한다. 이 함수들은 두 곳에서 똑같이 쓰인다.
- 학습 데이터의 라벨을 만들 때 (training/)
- 주행 중 백업 경로와 LANE 모드 진입 판정 (lane_detector 노드)

입력 BEV는 lane_detector 노드가 core/camera.py 로 만들어 준다.
- (H, W, 3) BGR uint8. 위쪽 = 전방, 왼쪽 = 차 왼쪽. 카메라가 못 보는 곳은 검정(0).
- 픽셀 ↔ 지면 좌표는 core/camera.py 의 grid_to_ground, ground_to_grid 로 바꾼다.
  좌표는 후륜축 기준이고 x 전방, y 왼쪽 + (m).
"""
from dataclasses import dataclass
from typing import List

import cv2
import numpy as np

from .camera import grid_to_ground


@dataclass(frozen=True)
class LaneParams:
    """lane_detector 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    calib_file: str                # ost.yaml 경로. launch가 bringup/config/ost.yaml 로 덮어쓴다
    cam_height_m: float            # 지면에서 렌즈 중심까지 (m)
    cam_pitch_deg: float           # 아래로 숙인 각도 (도)
    cam_x_m: float                 # 후륜축에서 렌즈 중심까지의 전방 거리 (m)
    bev_x_range_m: List[float]     # BEV가 덮는 전방 범위 [min, max] (m)
    bev_y_range_m: List[float]     # BEV가 덮는 좌우 범위 [min, max] (m). 왼쪽 +
    bev_res_m: float               # BEV 한 픽셀의 크기 (m)
    hsv_low: List[int]             # 노란색 하한 [H, S, V]. OpenCV의 H는 0~179
    hsv_high: List[int]            # 노란색 상한 [H, S, V]
    min_pixels: int                # 한 선으로 인정할 최소 픽셀 수
    lane_width_m: float            # 좌우 테이프 중심 사이의 거리 (m). 트랙에서 실측
    waypoint_dists_m: List[float]  # waypoint 를 찍을 전방 거리들 (m). 오름차순


def lane_mask(bev, params):
    """BEV에서 노란 테이프를 찾아 이진 마스크로 만든다. (담당: 카메라)

    방법
    1. BGR → HSV 후 cv2.inRange(hsv_low, hsv_high).
    2. 필요하면 cv2.morphologyEx 로 잡음을 지운다.

    Args:
        bev: (H, W, 3) BGR uint8
        params: LaneParams

    Returns:
        (H, W) uint8 배열. 테이프는 255, 나머지는 0. 입력과 크기가 같다.
    """
    hsv = cv2.cvtColor(np.asarray(bev), cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.asarray(params.hsv_low), np.asarray(params.hsv_high))


def lane_waypoints(mask, params):
    """마스크에서 차선 중심선 위의 waypoint 를 구한다. (담당: 카메라)

    방법 (수업 real.py 의 label_frame 과 같은 순서)
    1. 마스크 픽셀을 지면 좌표로 바꾼다. (grid_to_ground)
    2. 픽셀을 선으로 묶는다. 최대 두 개(왼쪽, 오른쪽). min_pixels 미만인 묶음은 버린다.
    3. 각 선을 y = f(x) 다항식으로 맞춘다. (전방 길이가 짧으면 1차, 길면 2차)
    4. 중심선을 만든다.
       - 두 선이 다 보이면 두 선의 가운데.
       - 한 선만 보이면 그 선에서 lane_width_m / 2 만큼 차선 안쪽으로 옮긴다.
         왼쪽 선인지 오른쪽 선인지는 선이 차의 어느 쪽(y 부호)에 있는지로 정한다.
    5. waypoint_dists_m 의 각 거리 d 에 대해, 중심선에서 후륜축(원점)에 가장 가까운 점부터
       호길이 d 만큼 앞의 점을 고른다. (수업 waypoint_along 과 같은 정의)

    Args:
        mask: lane_mask 의 결과
        params: LaneParams

    Returns:
        (xs, ys, valid, num_lines)
        xs, ys: waypoint_dists_m 과 길이가 같은 배열 (m). 가까운 점부터. 왼쪽이 y + 이다.
        valid: bool, 선을 하나라도 찾았는가
        num_lines: int, 0, 1, 2. 0이면 valid=False 이고 xs, ys 는 빈 배열
    """
    empty = np.zeros(0, dtype=float)
    dists = np.asarray(params.waypoint_dists_m, dtype=float)
    if not len(dists) or not np.all(np.isfinite(dists)) or np.any(dists <= 0):
        raise ValueError('waypoint distances must be finite and positive')
    if np.any(np.diff(dists) <= 0) or params.lane_width_m <= 0 or params.bev_res_m <= 0:
        raise ValueError('distances must increase; lane width and resolution must be positive')
    grid = (params.bev_x_range_m, params.bev_y_range_m, params.bev_res_m)
    n, labels, stats, _ = cv2.connectedComponentsWithStats((np.asarray(mask) > 0).astype(np.uint8))
    # Keep long tape fragments, not isolated reflections. All distances scale with
    # the configured resolution, track width and requested waypoint distances.
    candidates = []
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < params.min_pixels:
            continue
        points = grid_to_ground(*np.nonzero(labels == k), *grid)
        if np.ptp(points[:, 0]) >= dists[0] / 2:
            candidates.append(points)
    candidates.sort(key=len, reverse=True)

    def fit(points):
        degree = 2 if np.ptp(points[:, 0]) > dists[0] else 1
        return np.polyfit(points[:, 0], points[:, 1], degree)

    lanes = []
    tolerance = max(params.bev_res_m, params.lane_width_m / 8)
    for points in candidates:
        match = next((j for j, lane in enumerate(lanes)
                      if np.median(np.abs(np.polyval(fit(lane), points[:, 0]) - points[:, 1])) < tolerance), None)
        if match is not None:
            lanes[match] = np.vstack([lanes[match], points])
        elif len(lanes) < 2:
            lanes.append(points)
    if not lanes:
        return empty, empty.copy(), False, 0

    def sample(points):
        xs = np.arange(points[:, 0].min(), points[:, 0].max(), params.bev_res_m)
        return np.column_stack([xs, np.polyval(fit(points), xs)])

    paths = [sample(points) for points in lanes]
    if len(paths) == 2:
        # Pair by closest ground point, rather than equal x (biased on curves).
        first, second = paths
        distances = np.linalg.norm(first[:, None] - second[None], axis=2)
        mids = []
        for a, b, axis in ((first, second, 1), (second, first, 0)):
            nearest = distances.argmin(axis=axis)
            gaps = distances.min(axis=axis)
            ok = (gaps > params.lane_width_m / 2) & (gaps < params.lane_width_m * 1.5)
            mids.append((a[ok] + b[nearest[ok]]) / 2)
        center = np.vstack(mids)
        if len(center) < 3:
            return empty, empty.copy(), False, 2
    else:
        line = paths[0]
        tangent = np.column_stack([np.ones(len(line)), np.polyval(np.polyder(fit(lanes[0])), line[:, 0])])
        tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
        normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
        side = 1 if line[0, 1] > 0 else -1
        center = line - side * params.lane_width_m / 2 * normal

    # Near-camera blind area is extrapolated back to the rear axle. The far
    # end is limited to observed support, avoiding invented distant labels.
    xs = np.arange(min(0., center[:, 0].min()) - dists[0], center[:, 0].max(), params.bev_res_m)
    curve = np.column_stack([xs, np.polyval(fit(center), xs)])
    start = int(np.argmin(np.linalg.norm(curve, axis=1)))
    curve = curve[start:]
    if len(curve) < 2:
        return empty, empty.copy(), False, len(lanes)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(curve, axis=0), axis=1))]
    if arc[-1] < dists[-1]:
        return empty, empty.copy(), False, len(lanes)
    result = np.column_stack([np.interp(dists, arc, curve[:, col]) for col in range(2)])
    valid = bool(np.isfinite(result).all() and np.all(result[:, 0] > 0))
    if not valid:
        return empty, empty.copy(), False, len(lanes)
    return result[:, 0], result[:, 1], True, len(lanes)
