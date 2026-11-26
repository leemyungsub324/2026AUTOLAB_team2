"""점유 격자 지도에서 트랙 중심선을 뽑는다. rclpy import 금지.

ForzaETH global planner 의 앞부분(skeleton → 중심선)을 numpy·OpenCV 만으로 줄여 옮겼다.

순서
1. track_mask: 출발점에서 빈 칸을 채워(flood fill) 트랙 통로만 남긴다. 통로가 닫힌 고리여야 한다.
   차선 구간은 맵에 벽이 없으므로, planner 전용 맵에 테이프 경계를 그려 넣어 고리를 닫는다.
   fill_small_holes: 통로 안의 작은 섬(장애물)은 빈 칸으로 친다. 장애물은 시연 때 자리가 바뀔 수 있고,
   피하는 일은 REACTIVE 가 한다. 섬을 남기면 뼈대에 작은 고리가 생겨 중심선이 엉킨다.
2. skeleton: 통로를 1 px 두께의 뼈대로 깎는다 (Zhang-Suen).
3. prune_spurs: 끝점을 반복해서 지워 가지를 없앤다. 고리만 남는다.
4. order_loop: 고리 위의 픽셀을 출발점부터 한 방향으로 줄 세운다.
5. 좌표로 바꾸고 다듬어(smooth_closed) 일정 간격으로 다시 찍는다(resample_closed).

격자 좌표: 행 0 이 지도 위쪽(+y 끝)이다. map_server 의 PNG 와 같다.
    x = origin_x + (col + 0.5)·res,  y = origin_y + (H − row − 0.5)·res
"""
import cv2
import numpy as np

_NEIGHBORS = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]  # P2..P9 (시계 방향)


def world_to_px(xy, origin, res, height):
    xy = np.atleast_2d(np.asarray(xy, dtype=float))
    cols = (xy[:, 0] - origin[0]) / res - 0.5
    rows = height - 1 - ((xy[:, 1] - origin[1]) / res - 0.5)
    return np.column_stack([np.round(rows), np.round(cols)]).astype(int)


def px_to_world(rows, cols, origin, res, height):
    rows = np.asarray(rows, dtype=float)
    cols = np.asarray(cols, dtype=float)
    return np.column_stack([origin[0] + (cols + 0.5) * res,
                            origin[1] + (height - rows - 0.5) * res])


def track_mask(free, start_rc):
    """출발점과 이어진 빈 칸만 남긴다.

    Args:
        free: (H, W) bool. True = 지나갈 수 있는 칸
        start_rc: (row, col) 출발점. free 위여야 한다

    Returns:
        (H, W) bool
    """
    if not free[start_rc[0], start_rc[1]]:
        raise ValueError('출발점이 빈 칸이 아니다. 출발 위치나 맵 편집을 확인한다')
    img = free.astype(np.uint8)
    mask = np.zeros((img.shape[0] + 2, img.shape[1] + 2), np.uint8)
    cv2.floodFill(img, mask, (int(start_rc[1]), int(start_rc[0])), 2, flags=4)
    return img == 2


def fill_small_holes(mask, max_area_px):
    """통로(mask) 안에 갇힌 max_area_px 보다 작은 막힌 덩어리를 빈 칸으로 바꾼다."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats((~mask).astype(np.uint8), connectivity=4)
    h, w = mask.shape
    out = mask.copy()
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        touches_edge = x == 0 or y == 0 or x + bw >= w or y + bh >= h
        if area <= max_area_px and not touches_edge:
            out[labels == i] = True
    return out


def _neighbors(img):
    """각 픽셀의 P2..P9 (8, H, W). 바깥은 0."""
    pad = np.pad(img, 1)
    h, w = img.shape
    return np.stack([pad[1 + dr:1 + dr + h, 1 + dc:1 + dc + w] for dr, dc in _NEIGHBORS])


def skeleton(mask):
    """Zhang-Suen 세선화. 1 px 두께의 뼈대 (H, W) bool."""
    img = mask.astype(np.uint8)
    while True:
        changed = False
        for step in (0, 1):
            p = _neighbors(img)
            count = p.sum(axis=0)
            transitions = ((p == 0) & (np.roll(p, -1, axis=0) == 1)).sum(axis=0)
            p2, p4, p6, p8 = p[0], p[2], p[4], p[6]
            if step == 0:
                cond = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                cond = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            remove = (img == 1) & (count >= 2) & (count <= 6) & (transitions == 1) & cond
            if remove.any():
                img[remove] = 0
                changed = True
        if not changed:
            return img.astype(bool)


def prune_spurs(skel):
    """이웃이 하나뿐인 끝점을 더 없을 때까지 지운다. 닫힌 고리만 남는다."""
    img = skel.astype(np.uint8)
    while True:
        ends = (img == 1) & (_neighbors(img).sum(axis=0) <= 1)
        if not ends.any():
            return img.astype(bool)
        img[ends] = 0


def order_loop(skel, start_rc):
    """고리 픽셀을 출발점에서 가장 가까운 픽셀부터 한 방향으로 따라간다.

    Returns:
        (N, 2) int [row, col]. 고리를 한 바퀴 돈 순서. 출발점은 다시 넣지 않는다.
    """
    pts = np.argwhere(skel)
    if len(pts) == 0:
        raise ValueError('뼈대가 비었다. 통로가 닫힌 고리인지 확인한다')
    remaining = {tuple(p) for p in pts}
    cur = tuple(pts[np.argmin(np.hypot(*(pts - np.asarray(start_rc)).T))])
    order = [cur]
    remaining.discard(cur)
    while True:
        nxt = None
        for dr, dc in _NEIGHBORS[::2] + _NEIGHBORS[1::2]:   # 상하좌우 먼저, 대각선 나중
            cand = (cur[0] + dr, cur[1] + dc)
            if cand in remaining:
                nxt = cand
                break
        if nxt is None:
            break
        order.append(nxt)
        remaining.discard(nxt)
        cur = nxt
    if max(abs(cur[0] - order[0][0]), abs(cur[1] - order[0][1])) > 1 or len(order) < 8:
        raise ValueError(f'중심선이 고리로 닫히지 않는다 ({len(order)} px 에서 끊김). '
                         '통로에 끊긴 벽이나 갈림길이 없는지 planner 맵을 확인한다')
    return np.array(order)


def smooth_closed(xy, window):
    """닫힌 곡선을 window 점 이동평균으로 다듬는다."""
    if window <= 1:
        return np.asarray(xy, dtype=float)
    kernel = np.ones(window) / window
    pad = window // 2
    out = []
    for k in range(2):
        v = np.asarray(xy, dtype=float)[:, k]
        ext = np.r_[v[-pad:], v, v[:window - 1 - pad]]
        out.append(np.convolve(ext, kernel, mode='valid'))
    return np.column_stack(out)


def resample_closed(xy, ds):
    """닫힌 곡선을 호길이 ds 간격으로 다시 찍는다. 마지막 점 다음은 첫 점이다."""
    xy = np.asarray(xy, dtype=float)
    closed = np.vstack([xy, xy[:1]])
    seg = np.hypot(*np.diff(closed, axis=0).T)
    s = np.r_[0.0, np.cumsum(seg)]
    n = max(int(round(s[-1] / ds)), 3)
    s_new = np.linspace(0.0, s[-1], n, endpoint=False)
    return np.column_stack([np.interp(s_new, s, closed[:, 0]), np.interp(s_new, s, closed[:, 1])])


def orient(xy, start_xy, start_yaw):
    """출발점에서 가장 가까운 점부터 시작하고, 출발 방향으로 돌게 순서를 맞춘다."""
    xy = np.asarray(xy, dtype=float)
    i = int(np.argmin(np.hypot(*(xy - np.asarray(start_xy)).T)))
    xy = np.roll(xy, -i, axis=0)
    step = xy[1] - xy[0]
    if np.dot(step, [np.cos(start_yaw), np.sin(start_yaw)]) < 0:
        xy = np.vstack([xy[:1], xy[:0:-1]])
    return xy


def centerline(free, origin, res, start_xy, start_yaw, ds, smooth_window, max_hole_px=0):
    """지도 → 중심선과 통로 반폭. 위 함수들을 순서대로 부르는 조립 함수다.

    Args:
        free: (H, W) bool. True = 빈 칸 (planner 전용 맵: 테이프 경계를 벽으로 그려 넣은 것)
        origin: (x, y) 지도 왼쪽 아래 칸의 좌표 (map yaml 의 origin)
        res: m/px
        start_xy, start_yaw: 출발 위치와 방향 (map 좌표)
        ds: 중심선 점 간격 (m)
        smooth_window: 다듬기 창 (점 수, 다듬기 전 1 px 간격 기준)
        max_hole_px: 통로 안의 이보다 작은 섬(장애물)은 지운다

    Returns:
        (xy (N, 2), half_width (N,)): 중심선과 그 점에서 가장 가까운 벽까지의 거리 (m)
    """
    h = free.shape[0]
    start_rc = world_to_px(start_xy, origin, res, h)[0]
    mask = fill_small_holes(track_mask(free, start_rc), max_hole_px)
    loop = order_loop(prune_spurs(skeleton(mask)), start_rc)
    xy = px_to_world(loop[:, 0], loop[:, 1], origin, res, h)
    xy = orient(resample_closed(smooth_closed(xy, smooth_window), ds), start_xy, start_yaw)
    dist = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5) * res
    rc = world_to_px(xy, origin, res, h)
    rc[:, 0] = np.clip(rc[:, 0], 0, h - 1)
    rc[:, 1] = np.clip(rc[:, 1], 0, free.shape[1] - 1)
    return xy, dist[rc[:, 0], rc[:, 1]]
