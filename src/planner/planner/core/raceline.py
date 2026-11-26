"""중심선 → 최소 곡률 레이스라인 → 속도 프로파일. rclpy import 금지.

TUM global_racetrajectory_optimization 의 최소 곡률 문제를 quadprog 없이 numpy 로 푼다.
    경로 점 P_i = C_i + α_i·N_i    (C: 중심선, N: 왼쪽 법선, α: 옆으로 옮기는 양)
    곡률 ≈ 2차 차분 / ds² 이므로, Σ |P_{i-1} − 2P_i + P_{i+1}|² 을 최소로 하는 α 를 찾는다.
    조건: −(반폭 − 여유) <= α_i <= 반폭 − 여유
위 문제는 α 에 대한 상자 제약 최소제곱이라 active-set 으로 푼다 (box_lsq). 옮긴 뒤 법선이 바뀌므로
몇 번 되풀이한다 (TUM 도 반복한다).
근사의 한계: 점 수가 고정이라 2차 차분은 곡률 × ds² 이고, 길이가 짧아지면 ds 도 줄어든다. 그래서
순수한 최소 곡률보다 조금 짧은 길 쪽으로 간다 (링 통로에서는 바깥이 아니라 약간 안쪽). 코너를 깎아
곡률을 줄이는 효과는 그대로다 (test_stadium_corners_get_flatter).

속도 프로파일은 곡률 한계(v = √(a_lat / |κ|))에서 시작해 앞으로 한 번(가속 한계), 뒤로 한 번(감속 한계)
훑는다. 닫힌 고리라 두 바퀴씩 훑어 이음매를 맞춘다.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from planner.core.centerline import (centerline, fill_small_holes, orient, resample_closed,
                                     track_mask, world_to_px)


def closed_diff(v, k=1):
    """닫힌 곡선의 중앙 차분 (v[i+k] − v[i−k]) / 2."""
    return (np.roll(v, -k, axis=0) - np.roll(v, k, axis=0)) / 2.0


def normals(xy):
    """각 점의 왼쪽 단위 법선 (N, 2)."""
    t = closed_diff(xy)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    return np.column_stack([-t[:, 1], t[:, 0]])


def curvature(xy):
    """닫힌 곡선의 부호 있는 곡률 (1/m). 왼쪽으로 굽으면 +."""
    d1 = closed_diff(xy)
    d2 = np.roll(xy, -1, axis=0) - 2.0 * xy + np.roll(xy, 1, axis=0)
    cross = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
    return cross / np.maximum(np.linalg.norm(d1, axis=1) ** 3, 1e-12)


def arc_length(xy):
    """첫 점부터의 호길이 (N,)와 한 바퀴 길이."""
    seg = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)
    return np.r_[0.0, np.cumsum(seg)[:-1]], float(seg.sum())


def _second_diff_matrix(n):
    D = np.zeros((n, n))
    idx = np.arange(n)
    D[idx, (idx - 1) % n] = 1.0
    D[idx, idx] = -2.0
    D[idx, (idx + 1) % n] = 1.0
    return D


def box_lsq(H, g, lo, hi, max_iter=200, ridge=1e-9):
    """min ½αᵀHα − gᵀα, lo <= α <= hi 를 active-set 으로 푼다.

    풀 수 있는 변수끼리 연립방정식을 풀고, 한계를 넘은 변수는 한계에 묶는다. 묶인 변수 중
    안쪽으로 가고 싶은(기울기 부호로 판단) 것은 다시 푼다. 바뀌는 것이 없으면 끝난다.
    projected gradient 와 달리 무게가 크게 달라도(곡률 상한) 느려지지 않는다.
    """
    n = len(g)
    H = H + ridge * np.trace(H) / n * np.eye(n)
    at_lo = np.zeros(n, bool)
    at_hi = np.zeros(n, bool)
    alpha = np.clip(np.zeros(n), lo, hi)
    for _ in range(max_iter):
        fixed = at_lo | at_hi
        alpha = np.where(at_lo, lo, np.where(at_hi, hi, alpha))
        free = ~fixed
        if free.any():
            rhs = g[free] - H[np.ix_(free, fixed)] @ alpha[fixed]
            alpha[free] = np.linalg.solve(H[np.ix_(free, free)], rhs)
        new_lo = at_lo | (free & (alpha < lo))
        new_hi = at_hi | (free & (alpha > hi))
        grad = H @ np.clip(alpha, lo, hi) - g
        release = (new_lo & (grad < 0) & ~(free & (alpha < lo))) | \
                  (new_hi & (grad > 0) & ~(free & (alpha > hi)))
        new_lo &= ~release
        new_hi &= ~release
        if np.array_equal(new_lo, at_lo) and np.array_equal(new_hi, at_hi):
            break
        at_lo, at_hi = new_lo, new_hi
    return np.clip(alpha, lo, hi)


def min_curvature_offsets(center, lo, hi, iterations, weights=None):
    """중심선에서 법선 방향으로 옮길 양 α 와 옮긴 경로를 구한다.

    Args:
        center: (N, 2) 기준선. 간격이 거의 일정해야 한다 (resample_closed)
        lo, hi: (N,) α 의 아래·위 한계 (m). 왼쪽이 +
        iterations: active-set 최대 반복 수
        weights: (N,) 점마다 곡률을 줄이는 무게. 클수록 그 점의 곡률을 더 줄인다. None 이면 모두 1

    Returns:
        (alpha (N,), path (N, 2))
    """
    n = len(center)
    nrm = normals(center)
    D = _second_diff_matrix(n)
    if weights is not None:
        D = D * np.asarray(weights, dtype=float)[:, None]
    # 목적: |D(C + diag(N)α)|² (x, y 각각). A α ≈ −D C
    A = np.vstack([D * nrm[:, 0], D * nrm[:, 1]])
    b = -np.r_[D @ center[:, 0], D @ center[:, 1]]
    alpha = box_lsq(A.T @ A, A.T @ b, lo, hi, iterations)
    return alpha, center + alpha[:, None] * nrm


def raceline(center, half_width, margin, rounds, iterations):
    """최소 곡률 경로. 옮긴 경로에서 법선을 다시 구해 rounds 번 되풀이한다.

    벽까지의 여유는 처음 중심선 기준으로 지킨다: 누적 이동량 |Σα| <= 반폭 − margin.
    급한 코너(90°)에서는 법선끼리 겹쳐서 곡률을 충분히 못 줄인다. 곡률 상한은 limit_curvature 가 맞춘다.
    """
    path = np.asarray(center, dtype=float)
    limit = np.maximum(np.asarray(half_width, dtype=float) - margin, 0.0)
    total = np.zeros(len(path))
    for _ in range(rounds):
        alpha, path = min_curvature_offsets(path, -limit - total, limit - total, iterations)
        total += alpha
    return path


def clearance_at(xy, dist, origin, res):
    """점마다 가장 가까운 벽까지의 거리 (m). dist 는 통로 마스크의 거리변환 (m, PNG 행 순서)."""
    h, w = dist.shape
    cols = np.clip(np.round((xy[:, 0] - origin[0]) / res - 0.5).astype(int), 0, w - 1)
    rows = np.clip(np.round(h - 1 - ((xy[:, 1] - origin[1]) / res - 0.5)).astype(int), 0, h - 1)
    return dist[rows, cols]


def limit_curvature(path, dist, origin, res, kappa_max, min_clearance, ds, iterations):
    """곡률이 kappa_max 를 넘는 곳을 벽 여유를 지키며 편다.

    넘는 점과 앞뒤 3점을 이웃 두 점의 가운데 쪽으로 반씩 당긴다 (라플라시안). 옮긴 점이 벽에서
    min_clearance 보다 가까워지면 그 점은 옮기지 않는다. 매번 ds 간격으로 다시 찍는다.
    90° 코너는 바깥-안쪽-바깥으로 펴지며 반경이 커진다. 통로가 좁아 못 펴면 남은 점이 있다.

    Returns:
        (N, 2) 경로
    """
    path = resample_closed(path, ds)
    for _ in range(iterations):
        bad = np.abs(curvature(path)) > kappa_max
        if not bad.any():
            break
        near = np.convolve(np.r_[bad[-3:], bad, bad[:3]].astype(float), np.ones(7), 'valid') > 0
        mid = (np.roll(path, 1, axis=0) + np.roll(path, -1, axis=0)) / 2.0
        moved = np.where(near[:, None], 0.5 * (path + mid), path)
        ok = clearance_at(moved, dist, origin, res) >= min_clearance
        path = resample_closed(np.where(ok[:, None], moved, path), ds)
    return path


def speed_profile(kappa, ds, v_max, a_lat, a_accel, a_brake):
    """곡률과 차량 한계로 속도를 정한다 (닫힌 고리).

    Args:
        kappa: (N,) 1/m
        ds: (N,) 다음 점까지의 거리 (m)
        v_max: 최고 속도 (m/s)
        a_lat: 횡가속 한계 (m/s²). v = √(a_lat/|κ|)
        a_accel, a_brake: 가속·감속 한계 (m/s²)

    Returns:
        (N,) m/s
    """
    with np.errstate(divide='ignore'):
        v = np.minimum(np.sqrt(a_lat / np.maximum(np.abs(kappa), 1e-9)), v_max)
    n = len(v)
    for _ in range(2):   # 고리 이음매를 맞추려고 두 바퀴
        for i in range(n):   # 앞으로: 가속 한계
            j = (i + 1) % n
            v[j] = min(v[j], np.sqrt(v[i] ** 2 + 2.0 * a_accel * ds[i]))
        for i in range(n - 1, -1, -1):   # 뒤로: 감속 한계
            j = (i + 1) % n
            v[i] = min(v[i], np.sqrt(v[j] ** 2 + 2.0 * a_brake * ds[i]))
    return v


def lap_time(v, ds):
    """속도 프로파일로 한 바퀴 시간 (s). 구간 평균 속도로 나눈다."""
    v_next = np.roll(v, -1)
    return float(np.sum(2.0 * ds / np.maximum(v + v_next, 1e-9)))


@dataclass(frozen=True)
class PlannerParams:
    """오프라인 planner 설정. 값은 planner/config/planner.yaml 과 tools/motor_sim/vehicle.yaml 에 있다."""

    ds: float               # 경로 점 간격 (m)
    smooth_window: int      # 중심선 다듬기 창 (px 단위 점 수)
    hole_max_m2: float      # 통로 안의 이보다 작은 섬(장애물)은 없는 것으로 친다
    margin: float           # 벽(테이프)에서 남길 거리 (m). 차 반폭 + 여유
    rounds: int             # 최소 곡률 되풀이 수
    iterations: int         # 한 번 풀 때 반복 수
    v_max: float            # m/s
    a_accel: float          # m/s²
    a_lat: float            # m/s² (vehicle.yaml)
    a_brake: float          # m/s² (vehicle.yaml)
    wheelbase: float        # m. 곡률 상한 = tan(max_steer) / wheelbase × kappa_safety
    max_steer_deg: float
    kappa_safety: float     # 0~1. 조향 한계까지 쓰지 않게 남기는 비율
    kappa_iterations: int   # 곡률 상한 펴기 최대 반복 수
    min_clearance: float    # m. 곡률을 펼 때 벽·테이프에서 지킬 최소 거리 (차 반폭 + 여유)


def plan_track(free, origin, res, start_xy, start_yaw, p):
    """지도 → 레이스라인 표. 조립 함수.

    Returns:
        dict: center (N,2), half_width (N,), x, y, s, kappa, v (M,), length, lap_time
    """
    center, half_width = centerline(free, origin, res, start_xy, start_yaw, p.ds, p.smooth_window,
                                    int(p.hole_max_m2 / res ** 2))
    mask = fill_small_holes(track_mask(free, world_to_px(start_xy, origin, res, free.shape[0])[0]),
                            int(p.hole_max_m2 / res ** 2))
    dist = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5) * res
    kappa_max = np.tan(np.radians(p.max_steer_deg)) / p.wheelbase * p.kappa_safety
    path = raceline(center, half_width, p.margin, p.rounds, p.iterations)
    path = limit_curvature(path, dist, origin, res, kappa_max, p.min_clearance, p.ds,
                           p.kappa_iterations)
    path = orient(path, start_xy, start_yaw)
    kappa = curvature(path)
    s, length = arc_length(path)
    ds = np.diff(np.r_[s, length])
    v = speed_profile(kappa, ds, p.v_max, p.a_lat, p.a_accel, p.a_brake)
    return {'center': center, 'half_width': half_width, 'x': path[:, 0], 'y': path[:, 1],
            's': s, 'kappa': kappa, 'v': v, 'length': length, 'lap_time': lap_time(v, ds),
            'kappa_max': kappa_max, 'over_kappa': int(np.sum(np.abs(kappa) > kappa_max))}
