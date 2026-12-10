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
    # 12/10 밤: 테이프를 y = f(x) 대신 끝에서 끝으로 이어진 점열로 맞춘다 (90° 넘는 각진 코너, 앞을 가로지르는 테이프)
    voxel_m: float                 # 테이프 점을 이 격자로 솎아 점열을 만든다 (m). 테이프 폭(5 cm) 정도
    agree_tol_m: float             # 두 테이프로 만든 중심선이 보인 구간에서 이보다 벌어지면 하나만 쓴다 (m)
    ambiguous_end_m: float         # 한 테이프의 두 끝이 차에서 이 차이 안이면 두 방향 다 보고 직전 경로로 정한다 (m)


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
    """y = f(x) 다항식 계수. 점의 x 가 거의 한 곳에 모여 있으면 상수로 맞춘다. 조각을 선으로 묶을 때만 쓴다."""
    if np.ptp(xs) <= 0.0:
        return np.array([np.mean(ys)])
    return np.polyfit(xs, ys, min(deg, len(np.unique(xs)) - 1))


def _voxel_down(pts, voxel):
    """점들을 voxel 격자 칸마다 평균 하나로 솎는다 (M, 2)."""
    k = np.floor(pts / voxel).astype(np.int64)
    k -= k.min(axis=0)
    _, inv = np.unique(k[:, 0] * (int(k[:, 1].max()) + 1) + k[:, 1], return_inverse=True)
    inv = inv.ravel()
    cnt = np.bincount(inv)
    return np.column_stack([np.bincount(inv, pts[:, 0]) / cnt, np.bincount(inv, pts[:, 1]) / cnt])


def _nearest_dist(a, b):
    """점 묶음 a 와 b 사이 가장 가까운 거리 (m)."""
    return float(np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(-1)).min())


def _group_components(mask, params):
    """연결된 마스크 조각을 선으로 묶는다. 큰 조각부터, 가까운 선에 붙인다.

    같은 선으로 보는 조건 (둘 중 하나, 거리 < lane_width/2)
    - 조각 중심이 그 선을 직선으로 맞춘 연장선에 가깝다 (예전 규칙. 곧은 테이프가 끊긴 경우)
    - 조각의 점이 그 선의 점에 가깝다 (12/10 밤. 휜·꺾인 테이프가 끊기면 뒷조각은 직선 연장선에서 벗어나
      다른 "선" 이 됐다. 그 두 조각의 가운데를 경로로 써서 코너에서 조향이 풀렸다: 1210_1915·1925 CCW)
    서로 다른 두 테이프는 lane_width(1.0 m 넘게) 떨어져 있어 섞이지 않는다.

    Returns:
        list of (N, 2) 지면 점 배열. 픽셀 수가 많은 선부터.
    """
    bev = (params.bev_x_range_m, params.bev_y_range_m, params.bev_res_m)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    order = np.argsort(-stats[1:, cv2.CC_STAT_AREA]) + 1   # 0 은 배경
    groups = []   # [점 배열, 1차 계수, 솎은 점]
    for label in order:
        rows, cols = np.nonzero(labels == label)
        pts = grid_to_ground(rows, cols, *bev)
        coarse = _voxel_down(pts, params.voxel_m)
        cx, cy = pts.mean(axis=0)
        best, best_dist = None, params.lane_width_m / 2.0
        for group in groups:
            dist = min(abs(np.polyval(group[1], cx) - cy), _nearest_dist(coarse, group[2]))
            if dist < best_dist:
                best, best_dist = group, dist
        if best is None:
            groups.append([pts, _fit(pts[:, 0], pts[:, 1], 1), coarse])
        else:
            best[0] = np.vstack([best[0], pts])
            best[1] = _fit(best[0][:, 0], best[0][:, 1], 1)
            best[2] = np.vstack([best[2], coarse])
    lines = [g[0] for g in groups if len(g[0]) >= params.min_pixels]
    return sorted(lines, key=len, reverse=True)


def lane_waypoints(mask, params, prior=None):
    """마스크에서 차선 중심선 위의 waypoint 를 구한다. (담당: 카메라)

    방법
    1. 마스크 픽셀을 지면 좌표로 바꾼다. (grid_to_ground)
    2. 픽셀을 선으로 묶는다. 최대 두 개. min_pixels 미만인 묶음은 버린다. (_group_components)
    3. 선마다 끝에서 끝으로 이어진 점열을 만들고, 차가 있는 쪽 법선 방향으로 lane_width_m / 2 옮겨
       중심선 후보를 만든다. 두 선이면 실제로 보인 구간끼리 평균한다. (waypoints_from_lines)
    4. 중심선에서 후륜축(원점)에 가장 가까운 점부터 호길이 waypoint_dists_m 마다 점을 고른다.
       (수업 waypoint_along 과 같은 정의)

    Args:
        mask: lane_mask 의 결과
        params: LaneParams
        prior: 직전 프레임의 (xs, ys) 또는 None. 한 테이프의 어느 끝이 앞인지 모를 때와
            두 후보가 어긋날 때 이것에 가까운 쪽을 고른다.

    Returns:
        (xs, ys, valid, num_lines)
        xs, ys: waypoint_dists_m 과 길이가 같은 배열 (m). 가까운 점부터. 왼쪽이 y + 이다.
        valid: bool, 선을 하나라도 찾았는가
        num_lines: int, 0, 1, 2. 0이면 valid=False 이고 xs, ys 는 빈 배열
    """
    return waypoints_from_lines(_group_components(mask, params)[:2], params, prior)


def _tape_polyline(pts, voxel):
    """한 테이프의 점들 → 한쪽 끝에서 다른 끝까지 이어진 점열 (M, 2). 방향은 아직 정하지 않는다.

    y = f(x) 로 맞추면 앞을 가로지르거나 90° 넘게 꺾인 테이프를 나타낼 수 없다 (CCW 덕트 입구 코너).
    1. voxel 격자마다 점의 평균 하나로 솎는다 (테이프 폭 방향으로 1~2 개).
    2. 그 점들의 최소 신장 트리를 만들고, 트리에서 가장 먼 두 끝을 잇는 길을 고른다.
       테이프가 끊겨 있어도 트리가 가장 가까운 두 점으로 잇는다. 꺾인 모양(ㄱ자)도 그대로 따라간다.
    3. 이웃 5 점 평균으로 폭 방향 지그재그를 편다.
    """
    c = _voxel_down(pts, voxel)
    n = len(c)
    if n < 3:
        return c
    d = np.hypot(c[:, None, 0] - c[None, :, 0], c[:, None, 1] - c[None, :, 1])
    # Prim 최소 신장 트리
    adj = [[] for _ in range(n)]
    in_tree = np.zeros(n, dtype=bool)
    in_tree[0] = True
    best, best_from = d[0].copy(), np.zeros(n, dtype=int)
    for _ in range(n - 1):
        j = int(np.argmin(np.where(in_tree, np.inf, best)))
        i = int(best_from[j])
        adj[i].append(j)
        adj[j].append(i)
        in_tree[j] = True
        closer = ~in_tree & (d[j] < best)
        best[closer], best_from[closer] = d[j][closer], j

    def farthest(src):
        dist, prev, stack = np.full(n, -1.0), np.full(n, -1), [src]
        dist[src] = 0.0
        while stack:
            u = stack.pop()
            for v in adj[u]:
                if dist[v] < 0.0:
                    dist[v], prev[v] = dist[u] + d[u, v], u
                    stack.append(v)
        return int(np.argmax(dist)), prev

    a, _ = farthest(0)
    b, prev = farthest(a)
    path = [b]
    while path[-1] != a:
        path.append(int(prev[path[-1]]))
    poly = c[path]
    if len(poly) >= 3:
        padded = np.pad(poly, ((2, 2), (0, 0)), mode='edge')
        poly = np.column_stack([np.convolve(padded[:, k], np.ones(5) / 5.0, mode='valid') for k in range(2)])
    return poly


def _tangents(poly, w=2):
    """점마다 앞뒤 w 점을 잇는 방향 (단위 벡터). 테이프 폭 방향 흔들림에 덜 민감하다."""
    if len(poly) < 2:
        return np.tile([1.0, 0.0], (len(poly), 1))
    i = np.arange(len(poly))
    t = poly[np.minimum(i + w, len(poly) - 1)] - poly[np.maximum(i - w, 0)]
    return t / np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]


def _simplify(poly, eps):
    """Ramer–Douglas–Peucker: 점열을 eps 안에서 꺾인 선분으로 줄인다. 트랙 테이프는 곧은 선분을 각지게 이은 것이다."""
    keep = np.zeros(len(poly), dtype=bool)
    keep[[0, -1]] = True
    stack = [(0, len(poly) - 1)]
    while stack:
        i, j = stack.pop()
        if j - i < 2:
            continue
        d = poly[j] - poly[i]
        length = np.hypot(*d)
        rel = poly[i + 1:j] - poly[i]
        dist = np.abs(rel[:, 0] * d[1] - rel[:, 1] * d[0]) / length if length > 1e-9 else np.hypot(*rel.T)
        k = int(np.argmax(dist))
        if dist[k] > eps:
            keep[i + 1 + k] = True
            stack += [(i, i + 1 + k), (i + 1 + k, j)]
    return poly[keep]


def _center_from_tape(poly, half, eps):
    """테이프 점열(앞 방향으로 정렬됨) → 중심선 점열. 차(원점)가 있는 쪽으로 half 만큼 옮긴다.

    1. 점열을 꺾인 선분으로 줄인다 (_simplify).
    2. 선분마다 같은 쪽 법선으로 half 옮기고, 이웃 선분을 옮긴 직선의 교점으로 잇는다 (miter).
       점마다 법선으로 옮기면 꺾인 곳 바깥쪽에서 반지름 half 원호로 모서리를 깎아 0.5 m 일찍 꺾었다.
    어느 쪽으로 옮길지: 원점에 가장 가까운 선분에서 차가 테이프의 왼쪽인지 오른쪽인지 본다. 한 테이프 전체를
    같은 쪽으로 옮긴다. 곧은 왼쪽 테이프는 오른쪽으로, 앞을 가로지르는 테이프는 차 쪽으로 옮겨진다.
    """
    v = _simplify(poly, eps) if len(poly) > 2 else poly
    if len(v) < 2:
        return v
    d = np.diff(v, axis=0)
    d = d / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]
    # 원점에 가장 가까운 선분
    rel = -v[:-1]
    t = np.clip((rel * (v[1:] - v[:-1])).sum(1) / np.maximum(((v[1:] - v[:-1]) ** 2).sum(1), 1e-12), 0.0, 1.0)
    foot = v[:-1] + t[:, None] * (v[1:] - v[:-1])
    i = int(np.argmin(np.hypot(foot[:, 0], foot[:, 1])))
    side = 1.0 if d[i, 0] * (0.0 - foot[i, 1]) - d[i, 1] * (0.0 - foot[i, 0]) > 0.0 else -1.0
    n = side * np.column_stack([-d[:, 1], d[:, 0]])
    out = [v[0] + half * n[0]]
    for k in range(1, len(v) - 1):
        p0, p1 = v[k] + half * n[k - 1], v[k] + half * n[k]
        cross = d[k - 1, 0] * d[k, 1] - d[k - 1, 1] * d[k, 0]
        if abs(cross) < 1e-3:
            out.append((p0 + p1) / 2.0)
            continue
        # p0 + a·d[k−1] = p1 + b·d[k]
        a_ = ((p1 - p0)[0] * d[k, 1] - (p1 - p0)[1] * d[k, 0]) / cross
        joint = p0 + a_ * d[k - 1]
        out.append(joint if np.hypot(*(joint - v[k])) <= 4.0 * half else (p0 + p1) / 2.0)
    out.append(v[-1] + half * n[-1])
    return np.array(out)


def _resample(poly, step):
    """점열을 호길이 step 간격으로 다시 찍는다."""
    if len(poly) < 2:
        return poly
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(poly, axis=0).T))])
    s = np.arange(0.0, arc[-1] + 1e-9, step)
    return np.column_stack([np.interp(s, arc, poly[:, 0]), np.interp(s, arc, poly[:, 1])])


def _extended(center, reach, step):
    """중심선 앞뒤를 끝 방향 직선으로 reach 만큼 늘린다. (점열, 실제로 본 점인가) 를 돌려준다.

    차 바로 앞(카메라가 못 보는 0.6 m 안)과 보이는 곳 너머의 waypoint 를 찍기 위해서다 (예전과 같은 일).
    """
    if len(center) < 2:
        t0 = t1 = np.array([1.0, 0.0])
    else:
        t = _tangents(center)
        t0, t1 = t[0], t[-1]
    k = np.arange(1, int(np.ceil(reach / step)) + 1)[:, None] * step
    back = center[0] - k[::-1] * t0
    front = center[-1] + k * t1
    pts = np.vstack([back, center, front])
    seen = np.concatenate([np.zeros(len(back), bool), np.ones(len(center), bool), np.zeros(len(front), bool)])
    return pts, seen


def _from_axle(pts, seen, step, length, half):
    """후륜축에 가장 가까운 점부터 호길이 0, step, ... length 의 점과 '본 점' 표시.

    가장 가까운 점이 차에서 half 넘게 떨어져 있으면 (앞을 가로지르는 테이프로 만든 중심선은 차 앞을 지나간다)
    차는 그 중심선 위에 있지 않다. 차에서 그 점까지 곧은 길을 앞에 붙인다. 안 붙이면 그 점부터 호길이를 세어
    꺾는 곳보다 0.5 m 넘게 일찍 꺾었다 (가짜 장면, 꼭짓점 1.2 m 앞에서 +15°, 참값 0°).
    """
    i = int(np.argmin(np.hypot(pts[:, 0], pts[:, 1])))
    pts, seen = pts[i:], seen[i:]
    gap = float(np.hypot(*pts[0]))
    if gap > half:
        lead = np.linspace(0.0, 1.0, max(int(gap / step), 1), endpoint=False)[:, None] * pts[0]
        pts, seen = np.vstack([lead, pts]), np.concatenate([np.zeros(len(lead), bool), seen])
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    s = np.arange(0.0, length + 1e-9, step)
    xy = np.column_stack([np.interp(s, arc, pts[:, 0]), np.interp(s, arc, pts[:, 1])])
    near = np.clip(np.searchsorted(arc, s), 0, len(arc) - 1)
    return xy, seen[near] & (s <= arc[-1])


def _candidates(pts, params, reach):
    """한 테이프 → 중심선 후보들 [(점열, 본 점)]. 앞이 어느 끝인지 확실하면 하나, 아니면 둘 (양쪽 방향)."""
    poly = _tape_polyline(pts, params.voxel_m)
    ends = np.hypot(poly[[0, -1], 0], poly[[0, -1], 1])
    orders = [poly] if ends[0] <= ends[1] else [poly[::-1]]
    if abs(ends[0] - ends[1]) < params.ambiguous_end_m:
        orders.append(orders[0][::-1])
    out = []
    for p in orders:
        center = _resample(_center_from_tape(p, params.lane_width_m / 2.0, params.voxel_m), params.voxel_m)
        out.append(_from_axle(*_extended(center, reach, params.voxel_m), params.voxel_m, reach,
                              params.lane_width_m / 2.0))
    return out


def _closest_to_prior(cands, prior, dists, step):
    """후보 [(xy, seen)] 중 waypoint 거리의 점들이 직전 경로에 가장 가까운 것. 직전 경로가 없으면 첫 후보.

    xy 는 후륜축부터 호길이 step 간격이라 거리 d 의 점은 xy[d / step] 이다.
    """
    if prior is None or len(prior[0]) != len(dists) or len(cands) == 1:
        return cands[0]
    target = np.column_stack(prior)

    def err(c):
        xy = c[0]
        k = np.clip(np.round(dists / step).astype(int), 0, len(xy) - 1)
        return float(np.mean(np.hypot(*(xy[k] - target).T)))
    return min(cands, key=err)


def waypoints_from_lines(lines, params, prior=None):
    """_group_components 가 고른 선(최대 2개)의 지면 점들로 waypoint 를 만든다. 반환은 lane_waypoints 와 같다.

    12/10 밤: 예전에는 선을 y = f(x) 로 맞추고 두 선이면 같은 x 의 y 를 평균했다. 각진 코너와 앞을 가로지르는
    테이프에서 틀렸다 (1210_1915·1925 CCW 덕트 입구: 조향 15~17° → 4~9°, 마지막엔 반대로). CW 코너에서도
    두 선 프레임의 2.5 m 점이 꺾는 반대쪽에 찍혀 조향이 프레임마다 −3 ↔ −21° 로 흔들렸다 (1926 15.2~15.6 s).
    1. 선마다 점열(_tape_polyline) → 차 쪽 법선으로 half 옮긴 중심선 후보 (_center_from_tape).
       앞이 어느 끝인지 모르면 (두 끝이 차에서 비슷한 거리) 두 방향 다 후보로 두고 prior 에 가까운 것을 쓴다.
    2. 두 선이면 두 후보를 후륜축에서 같은 호길이끼리 맞춘다. 둘 다 실제로 본 곳은 평균, 하나만 본 곳은 그것,
       둘 다 늘린 곳은 더 멀리까지 본 후보의 연장선. 본 구간이 겹치는 곳에서 agree_tol_m 넘게 벌어지면
       평균하지 않고 하나만 쓴다 (prior 에 가까운 것, 없으면 픽셀이 많은 선).
    """
    if not lines:
        return np.array([]), np.array([]), False, 0
    dists = np.asarray(params.waypoint_dists_m, dtype=float)
    reach = float(dists.max()) + 0.5
    per_line = [_closest_to_prior(_candidates(np.asarray(p, dtype=float), params, reach), prior, dists, params.voxel_m)
                for p in lines]
    if len(per_line) == 1:
        xy, _ = per_line[0]
    else:
        (a, sa), (b, sb) = per_line
        both = sa & sb
        gap = np.hypot(*(a - b).T)
        if both.any() and np.median(gap[both]) > params.agree_tol_m:
            xy, _ = _closest_to_prior(per_line, prior, dists, params.voxel_m)   # 어긋남: 픽셀이 많은 선(첫째)이 기본
        else:
            far_a = np.nonzero(sa)[0].max() if sa.any() else -1
            far_b = np.nonzero(sb)[0].max() if sb.any() else -1
            xy = np.where(sa[:, None] & ~sb[:, None], a, b)
            xy = np.where(both[:, None], (a + b) / 2.0, xy)
            neither = ~sa & ~sb
            xy[neither] = (a if far_a >= far_b else b)[neither]
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    return np.interp(dists, arc, xy[:, 0]), np.interp(dists, arc, xy[:, 1]), True, len(per_line)
