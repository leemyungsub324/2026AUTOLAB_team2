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

from perception.core.camera import grid_to_ground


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
    follow_side: str               # center: 두 선 가운데 | left | right: 두 선이 안 맞을 때 그쪽 선만 따라간다 (_pick_side)
    pair_width_tol_m: float        # 두 선 간격이 lane_width_m 에서 이보다 벗어나면 안 맞는 쌍으로 본다 (_pair_consistent)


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
    hsv = cv2.cvtColor(np.asarray(bev, dtype=np.uint8), cv2.COLOR_BGR2HSV)
    # 작은 잡음은 lane_waypoints 가 min_pixels 로 거른다. 모폴로지는 쓰지 않는다.
    return cv2.inRange(hsv, np.array(params.hsv_low, dtype=np.uint8),
                       np.array(params.hsv_high, dtype=np.uint8))


def _fit(xs, ys, deg):
    """y = f(x) 다항식 계수. 점의 x 가 거의 한 곳에 모여 있으면 상수로 맞춘다."""
    if np.ptp(xs) <= 0.0:
        return np.array([np.mean(ys)])
    return np.polyfit(xs, ys, min(deg, len(np.unique(xs)) - 1))


def _group_components(mask, params):
    """연결된 마스크 조각을 선으로 묶는다. 큰 조각부터, 가까운 선(lane_width/2 이내)에 붙인다.

    Returns:
        list of (N, 2) 지면 점 배열. 픽셀 수가 많은 선부터.
    """
    bev = (params.bev_x_range_m, params.bev_y_range_m, params.bev_res_m)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    order = np.argsort(-stats[1:, cv2.CC_STAT_AREA]) + 1   # 0 은 배경
    # 12/15: 예전에는 조각마다 labels == label 로 그림 전체를 훑고, 조각이 붙을 때마다 선의 모든 점을 다시 polyfit 했다.
    # 시간이 잡음 조각 수에 비례해 개발 PC 에서 300 조각 98 ms, 900 조각 320 ms. Jetson 1215_2147 덕트 출구에서
    # /lane_state 가 3 초 동안 5 Hz 로 떨어졌다 (카메라는 40 Hz). 묶는 규칙은 그대로 두고 계산만 바꾼다.
    # - 픽셀을 조각 번호로 한 번 정렬해 꺼낸다 (stable 이라 조각 안 순서는 np.nonzero 와 같다).
    # - 1차 맞춤은 선마다 합(n, Σx, Σy, Σx², Σxy)을 쌓아 최소제곱 식으로 푼다 (polyfit 과 같은 직선, 부동소수 오차만 다르다).
    # - 가장 가까운 선은 모든 선의 계수 배열로 한 번에 잰다 (같은 거리면 먼저 생긴 선, 예전과 같다).
    flat = labels.ravel()
    idx = np.flatnonzero(flat)
    idx = idx[np.argsort(flat[idx], kind='stable')]
    ends = np.cumsum(np.bincount(flat[idx], minlength=count))   # ends[L] = 조각 L 까지의 픽셀 수 (배경 0 개)
    width = labels.shape[1]
    parts, sums = [], []   # 선마다 [점 배열들], [n, Σx, Σy, Σx², Σxy, x 최소, x 최대]
    slope, icept = np.zeros(len(order)), np.zeros(len(order))   # 선마다 y = slope·x + icept
    for label in order:
        rows, cols = np.divmod(idx[ends[label - 1]:ends[label]], width)
        pts = grid_to_ground(rows, cols, *bev)
        cx, cy = pts.mean(axis=0)
        x, y = pts[:, 0], pts[:, 1]
        add = np.array([len(x), x.sum(), y.sum(), (x * x).sum(), (x * y).sum()])
        g = len(parts)
        best = None
        if g:
            dist = np.abs(slope[:g] * cx + icept[:g] - cy)
            k = int(np.argmin(dist))
            if dist[k] < params.lane_width_m / 2.0:
                best = k
        if best is None:
            parts.append([pts])
            sums.append([*add, x.min(), x.max()])
            best = g
        else:
            parts[best].append(pts)
            s = sums[best]
            s[:5] = [a + b for a, b in zip(s[:5], add)]
            s[5], s[6] = min(s[5], x.min()), max(s[6], x.max())
        n, sx, sy, sxx, sxy, lo, hi = sums[best]
        if hi - lo <= 0.0:   # _fit 과 같다: x 가 한 곳이면 상수
            slope[best], icept[best] = 0.0, sy / n
        else:
            slope[best] = (n * sxy - sx * sy) / (n * sxx - sx * sx)
            icept[best] = (sy - slope[best] * sx) / n
    lines = [np.vstack(p) for p, s in zip(parts, sums) if s[0] >= params.min_pixels]
    return sorted(lines, key=len, reverse=True)


def _line_func(pts, params):
    """선의 점들로 y = f(x) 함수를 만든다. 보이는 x 범위 밖은 끝의 기울기로 직선 연장한다."""
    x_lo, x_hi = pts[:, 0].min(), pts[:, 0].max()
    span = max(params.waypoint_dists_m) - min(params.waypoint_dists_m)
    coef = _fit(pts[:, 0], pts[:, 1], 2 if x_hi - x_lo >= span else 1)
    slope = np.polyder(coef) if len(coef) > 1 else np.array([0.0])

    def f(x):
        x = np.asarray(x, dtype=float)
        edge = np.clip(x, x_lo, x_hi)
        return np.polyval(coef, edge) + np.polyval(slope, edge) * (x - edge)
    return f, x_lo


def lane_waypoints(mask, params):
    """마스크에서 차선 중심선 위의 waypoint 를 구한다. (담당: 카메라)

    방법 (수업 real.py 의 label_frame 과 같은 순서)
    1. 마스크 픽셀을 지면 좌표로 바꾼다. (grid_to_ground)
    2. 픽셀을 선으로 묶는다. 최대 두 개(왼쪽, 오른쪽). min_pixels 미만인 묶음은 버린다.
    3. 각 선을 y = f(x) 다항식으로 맞춘다. (전방 길이가 짧으면 1차, 길면 2차)
    4. 중심선을 만든다. follow_side 가 left/right 면 두 선이 서로 맞을 때(_pair_consistent)만 가운데를 쓰고,
       안 맞으면 그쪽 선만 쓴다 (_pick_side).
       - 두 선이 다 보이면 두 선의 가운데.
       - 한 선만 보이면 그 선에서 lane_width_m / 2 만큼 차선 안쪽으로 옮긴다. 선의 법선 방향으로 옮긴다.
         왼쪽 선인지 오른쪽 선인지는 선이 차의 어느 쪽(y 부호)에 있는지로 정한다.
         12/10: 예전에는 y 방향으로만 옮겨서, 선이 기운 코너에서 중심선이 바깥 선 쪽으로 붙었다
         (기울기 θ 면 실제 간격이 half·cos θ). 코너의 90 % 가 한 선이라 조향이 모자랐다 (1210_1739·1742).
    5. waypoint_dists_m 의 각 거리 d 에 대해, 중심선에서 후륜축(원점)에 가장 가까운 점부터
       호길이 d 만큼 앞의 점을 고른다. (수업 waypoint_along 과 같은 정의)

    Args:
        mask: lane_mask 의 결과
        params: LaneParams

    Returns:
        (xs, ys, valid, num_lines)
        xs, ys: waypoint_dists_m 과 길이가 같은 배열 (m). 가까운 점부터. 왼쪽이 y + 이다.
        valid: bool, 선을 하나라도 찾았는가
        num_lines: int, 0, 1, 2. 찾은 선 수 (follow_side 로 하나만 썼어도 찾은 수). 0이면 valid=False 이고 xs, ys 는 빈 배열
    """
    if params.follow_side not in FOLLOW_SIDES:
        raise ValueError(f'follow_side 는 {FOLLOW_SIDES} 중 하나: {params.follow_side!r}')
    lines = _group_components(mask, params)[:2]
    use = lines if len(lines) == 2 and _pair_consistent(lines, params) else _pick_side(lines, params)
    xs, ys, valid, _ = waypoints_from_lines(use, params)
    return xs, ys, valid, len(lines)


def _pair_consistent(lines, params):
    """두 선이 한 차선의 왼쪽·오른쪽 테이프로 믿을 만한가. 그러면 follow_side 와 상관없이 두 선 가운데를 쓴다.

    12/10 밤: 바깥 선만 따라가자 (MS_1210_LANE_2) 직선에서 진동이 커졌다. 옆 테이프 하나는 1 m 넘게 떨어져 짧게만
    보여 기울기 오차가 크다. 예전 bag 직선에서 한 선 프레임의 조향은 프레임마다 중앙 0.8~1.8° 바뀌었고
    두 선 프레임은 0.2° 였다 (1210_1915·1916·1925·1926). 직선은 75~93 % 가 두 선이었다.
    조건 (모두)
    - 두 선이 차의 왼쪽과 오른쪽에 하나씩 있다 (가장 가까운 곳의 y 부호가 다르다).
      1915 CCW 의 잘못 잡힌 "두 번째 선" 은 첫 선에서 −0.5~+0.4 m 로 같은 쪽이었다.
    - 두 선이 보이는 곳부터 가장 먼 waypoint 거리까지 간격(두 선 평균 기울기의 법선 방향)이
      lane_width_m ± pair_width_tol_m 안이다. 연장한 두 선이 벌어지거나 모이면 먼 waypoint 가 틀린다
      (CW 1916·1926 코너: 두 선 프레임의 2.5 m 점이 꺾는 반대쪽에 찍혔다).
    """
    (f_a, lo_a), (f_b, lo_b) = [_line_func(pts, params) for pts in lines]
    if np.sign(f_a(lo_a)) == np.sign(f_b(lo_b)):
        return False
    x0 = max(lo_a, lo_b)
    x = np.linspace(x0, max(x0, max(params.waypoint_dists_m)), 20)
    mid_slope = np.gradient((f_a(x) + f_b(x)) / 2.0, x) if np.ptp(x) > 0.0 else np.zeros_like(x)
    gap = np.abs(f_a(x) - f_b(x)) / np.hypot(1.0, mid_slope)
    return bool(np.all(np.abs(gap - params.lane_width_m) <= params.pair_width_tol_m))


FOLLOW_SIDES = ('center', 'left', 'right')


def _pick_side(lines, params):
    """follow_side 가 left/right 면 그쪽 선 하나만 남긴다. 그쪽 선이 없으면 lines 그대로 (예전처럼).
    두 선이 서로 맞으면(_pair_consistent) lane_waypoints 가 이 함수를 부르지 않고 가운데를 쓴다.

    12/10 밤: 코스 방향(course:=cw|ccw)을 알면 카메라 구간 코너는 모두 같은 쪽으로 꺾는다 (CW 오른쪽, CCW 왼쪽).
    바깥 선(CW 왼쪽, CCW 오른쪽)만 따라가면 두 선 맞춤이 틀리는 프레임을 피한다.
    - 1210_1915·1925 CCW 덕트 입구 코너: 한 선일 때 조향 +11~17° 였는데 두 번째 선이 잡히는 순간 4~9° 로 풀려 AEB.
      그 "두 번째 선" 은 첫 선에서 −0.5~+0.4 m (진짜 안쪽 테이프면 1.17 m) 로, 끊긴 바깥 테이프 조각으로 보인다.
    - CW 1916·1926 코너: 두 선 프레임의 2.5 m 점이 꺾는 반대쪽(+0.6~+0.9 m)에 찍혀 조향이 −3 ↔ −21° 로 흔들렸다.
    어느 쪽 선인지는 한 선 처리와 같게, 선이 차에 가장 가까운 곳에서 y 부호로 정한다.
    같은 쪽에 선이 둘이면 가까운 곳의 y 가 그쪽 차선 경계 자리(±lane_width_m/2)에 더 가까운 선을 쓴다.
    12/14: 예전에는 더 바깥 선을 골랐다. 코너 앞에서 바깥 테이프가 꺾여 앞을 가로지르면 세로 조각(y −0.4~−0.6)과
    가로 조각(연장하면 y −0.7~−1.35)이 따로 묶이는데, 가로 조각의 y 가 프레임마다 세로 조각보다 바깥이었다 안이었다 해서
    고른 선이 프레임마다 바뀌었다 (1210_1724 9.5~9.8 s, 조향 1 ↔ 5°). 움직이는 프레임 기준 1721·1724 에서
    한 선 프레임 직선 |Δ조향| p90 4.08 → 2.51°, 전체 p90 4.34 → 3.89°, 코너 조향 중앙 19.1° 그대로.
    """
    if params.follow_side not in FOLLOW_SIDES:
        raise ValueError(f'follow_side 는 {FOLLOW_SIDES} 중 하나: {params.follow_side!r}')
    if params.follow_side == 'center' or not lines:
        return lines
    near_y = []
    for pts in lines:
        f, lo = _line_func(pts, params)
        near_y.append(float(f(lo)))
    want = 1.0 if params.follow_side == 'left' else -1.0
    match = [(y, pts) for y, pts in zip(near_y, lines) if np.sign(y) == want]
    if not match:
        return lines
    return [min(match, key=lambda m: abs(m[0] - want * params.lane_width_m / 2.0))[1]]


def _offset_along_normal(f, x, dist):
    """y = f(x) 위의 점들을 왼쪽 법선 방향으로 dist 만큼 옮긴다 (dist < 0 이면 오른쪽). (x, y) 점열.

    옮긴 곡선이 뒤로 접히는 곳(급한 곡선 안쪽)은 버려서 x 가 늘어나는 점만 남긴다.
    """
    y = f(x)
    slope = np.gradient(y, x)
    norm = np.hypot(1.0, slope)
    xs, ys = x - dist * slope / norm, y + dist / norm
    keep = xs >= np.maximum.accumulate(xs)
    return xs[keep], ys[keep]


def waypoints_from_lines(lines, params):
    """_group_components 가 고른 선(최대 2개)의 지면 점들로 waypoint 를 만든다. 반환은 lane_waypoints 와 같다."""
    if not lines:
        return np.array([]), np.array([]), False, 0
    funcs = [_line_func(pts, params) for pts in lines]

    half = params.lane_width_m / 2.0
    if len(funcs) == 2:
        (f_a, lo_a), (f_b, lo_b) = funcs
        x_ref = max(lo_a, lo_b)

        def center(x):
            return x, (f_a(x) + f_b(x)) / 2.0
    else:
        (f_one, lo_one), = funcs
        inward = -half if f_one(lo_one) > 0.0 else half   # 왼쪽 선이면 오른쪽(-)으로 옮긴다

        def center(x):
            return _offset_along_normal(f_one, x, inward)

    # 중심선을 차 뒤쪽까지 샘플해 후륜축에서 가장 가까운 점을 찾고, 거기서 호길이로 잰다.
    reach = max(params.waypoint_dists_m)
    x, y = center(np.arange(-reach, 2.0 * reach, params.bev_res_m))
    start = int(np.argmin(np.hypot(x, y)))
    x, y = x[start:], y[start:]
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    dists = np.asarray(params.waypoint_dists_m, dtype=float)
    return np.interp(dists, arc, x), np.interp(dists, arc, y), True, len(funcs)
