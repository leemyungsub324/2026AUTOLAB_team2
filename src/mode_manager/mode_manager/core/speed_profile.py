"""코스 위치 s 로 정하는 속도 상한 (속도 프로파일). rclpy import 금지. numpy 만 쓴다.

한 바퀴 경로(닫힌 곡선)를 미리 알면, 곡률이 큰 곳(코너)은 느리게, 직선은 빠르게, 그리고 코너 앞에서는
감속이 제때 끝나도록 미리 줄이는 속도표 v(s) 를 만들 수 있다. 경로는 SLAM 으로 1 바퀴 돌며 얻은 궤적
(tools/slam_test) 이나 코스 기억(local_planner/core/course.py) 의 가운데 선을 쓴다.

만드는 순서 (build_profile)
0. 후진으로 되짚은 부분을 지운다 (remove_backtrack). SLAM 궤적에는 AEB 뒤 후진이 섞여 있다.
1. 경로를 ds 간격으로 다시 찍고(resample_closed) 원형 이동평균으로 매끄럽게 한다 (smooth_m).
2. 방향각을 s 로 미분해 곡률 κ(s) 를 구한다 (path_curvature).
3. 코너 한계: v ≤ sqrt(a_lat / |κ|) 와 v ≤ v_max.
4. 앞으로 한 번(가속 a_acc), 뒤로 한 번(감속 a_brake) 훑어 v² 가 2·a·ds 보다 빨리 변하지 않게 한다.
   닫힌 경로라 한 바퀴를 두 번 돌려 출발점 근처도 맞춘다.

주행 중 (speed_cap)
- 지금 s 에서 preview_m 앞까지의 최솟값을 상한으로 쓴다. 측위의 앞뒤 오차(1203_1554 2바퀴째 p95 0.8 m)와
  명령 지연만큼 일찍 감속하게 하는 여유다.
- 경로가 1 m 간격으로 나란히 지나는 곳(덕트 안쪽 섬 양쪽)이 있어서, s 는 바로 전 s 근처에서만 찾는다
  (project_s 의 window_m).

반응형(wall/gap/DWA, ttc_cap, AEB)은 그대로 둔다. 이 상한은 그 위에 min 으로만 얹는다.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ProfileParams:
    ds: float          # m, 속도표 간격
    smooth_m: float    # m, 경로를 매끄럽게 할 이동평균 길이 (SLAM 궤적의 톱니를 지운다)
    v_max: float       # m/s, 직선 최고 속도
    v_min: float       # m/s, 속도표의 하한 (곡률이 커도 이보다 낮추지 않는다)
    a_lat: float       # m/s², 코너에서 허용하는 옆 가속도
    a_acc: float       # m/s², 가속 한계 (모터 a_max, mode_manager max_accel 이하)
    a_brake: float     # m/s², 감속 한계 (mode_manager max_decel 이하로 여유 있게)


@dataclass(frozen=True)
class Profile:
    xy: np.ndarray      # (N, 2) 매끄럽게 한 경로, ds 간격
    kappa: np.ndarray   # (N,) 곡률 1/m, 왼쪽 +
    v: np.ndarray       # (N,) 속도 상한 m/s
    ds: float

    @property
    def length(self):
        return float(len(self.v) * self.ds)


def remove_backtrack(xy, min_step, max_turn_deg=120.0):
    """후진(AEB 뒤 recover)으로 지나온 길을 되짚은 부분을 지운다.

    min_step 이상 떨어진 점만 이어 붙이고, 새 점이 직전 진행 방향과 max_turn_deg 넘게 꺾이면
    (되돌아가면) 남긴 점을 뒤에서부터 지운다. 다시 앞으로 가면 그 점들이 새로 붙는다.
    """
    keep = [np.asarray(xy[0], dtype=float)]
    cos_max = np.cos(np.radians(max_turn_deg))
    for q in np.asarray(xy, dtype=float)[1:]:
        if np.hypot(*(q - keep[-1])) < min_step:
            continue
        while len(keep) >= 2:
            a, b = keep[-1] - keep[-2], q - keep[-1]
            if a @ b >= cos_max * np.hypot(*a) * np.hypot(*b):
                break
            keep.pop()
        if np.hypot(*(q - keep[-1])) >= min_step:
            keep.append(q)
    return np.array(keep)


def resample_closed(xy, ds):
    """닫힌 경로(끝 → 처음이 이어진다)를 호 길이 ds 간격으로 다시 찍는다. 제자리 점은 버린다."""
    xy = np.asarray(xy, dtype=float)
    step = np.hypot(*np.diff(xy, axis=0).T)
    xy = xy[np.concatenate([[True], step > 1e-6])]
    loop = np.vstack([xy, xy[:1]])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(loop, axis=0).T))])
    n = max(int(round(s[-1] / ds)), 3)
    q = np.arange(n) * (s[-1] / n)
    return np.stack([np.interp(q, s, loop[:, 0]), np.interp(q, s, loop[:, 1])], 1)


def _circ_smooth(a, n):
    """닫힌 배열의 원형 이동평균. n 은 홀수로 맞춘다."""
    n = max(int(n) | 1, 1)
    if n <= 1:
        return a
    k = n // 2
    padded = np.concatenate([a[-k:], a, a[:k]])
    return np.convolve(padded, np.ones(n) / n, mode='valid')


def path_curvature(xy, ds, smooth_m):
    """ds 간격 닫힌 경로 → (매끄럽게 한 경로, 곡률). 곡률은 왼쪽으로 돌면 +."""
    n = int(round(smooth_m / ds))
    sm = np.stack([_circ_smooth(xy[:, 0], n), _circ_smooth(xy[:, 1], n)], 1)
    d = np.roll(sm, -1, axis=0) - np.roll(sm, 1, axis=0)
    th = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    dth = np.roll(th, -1) - np.roll(th, 1)
    dth = (dth + np.pi) % (2 * np.pi) - np.pi      # 끝과 처음 사이의 2π 점프 제거
    seg = np.hypot(*(np.roll(sm, -1, axis=0) - np.roll(sm, 1, axis=0)).T)
    kappa = dth / np.maximum(seg, 1e-9)
    return sm, _circ_smooth(kappa, n)


def limit_accel(v, ds, a_acc, a_brake):
    """닫힌 속도표에 가속·감속 한계를 건다. 두 바퀴를 돌려 끝과 처음 사이도 맞춘다."""
    v = np.array(v, dtype=float)
    n = len(v)
    for _ in range(2):
        for i in range(2 * n):               # 앞으로: 가속 한계
            a, b = i % n, (i + 1) % n
            v[b] = min(v[b], np.sqrt(v[a] ** 2 + 2 * a_acc * ds))
        for i in range(2 * n, 0, -1):        # 뒤로: 감속 한계
            a, b = (i - 1) % n, i % n
            v[a] = min(v[a], np.sqrt(v[b] ** 2 + 2 * a_brake * ds))
    return v


def build_profile(xy, p):
    """한 바퀴 경로 (N, 2) → Profile. 후진 구간은 지운다 (remove_backtrack)."""
    pts = resample_closed(remove_backtrack(xy, p.ds / 2), p.ds)
    sm, kappa = path_curvature(pts, p.ds, p.smooth_m)
    with np.errstate(divide='ignore'):
        v_corner = np.sqrt(p.a_lat / np.abs(kappa))
    v = np.clip(np.minimum(v_corner, p.v_max), p.v_min, p.v_max)
    v = limit_accel(v, p.ds, p.a_acc, p.a_brake)
    return Profile(sm, kappa, np.maximum(v, p.v_min), p.ds)


def lap_time(profile):
    """속도표를 그대로 따라가면 걸리는 한 바퀴 시간 (s). 구간 평균 속도로 나눈다."""
    v = profile.v
    return float(np.sum(2 * profile.ds / (v + np.roll(v, -1))))


def project_s(profile, x, y, s_prev=None, window_m=None):
    """지도 좌표 (x, y) 에 가장 가까운 경로 위 s (m). s_prev 가 있으면 그 앞뒤 window_m 안에서만 찾는다."""
    n = len(profile.v)
    if s_prev is None or window_m is None:
        idx = np.arange(n)
    else:
        k = int(round(window_m / profile.ds))
        idx = (int(round(s_prev / profile.ds)) + np.arange(-k, k + 1)) % n
    d2 = (profile.xy[idx, 0] - x) ** 2 + (profile.xy[idx, 1] - y) ** 2
    return float(idx[int(np.argmin(d2))] * profile.ds)


def speed_cap(profile, s, preview_m):
    """s 에서 preview_m 앞까지 속도표의 최솟값 (m/s)."""
    n = len(profile.v)
    i0 = int(np.floor(s / profile.ds))
    k = int(np.ceil(preview_m / profile.ds))
    return float(np.min(profile.v[(i0 + np.arange(k + 1)) % n]))
