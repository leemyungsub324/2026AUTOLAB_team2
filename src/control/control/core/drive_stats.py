"""속도 명령과 실제 속도(/odom)를 비교한다. scripts/speed_report.py 가 rosbag 을 읽어 부른다.

시각은 모두 같은 시계(초)여야 한다. bag 의 기록 시각을 쓰면 된다.
"""
import numpy as np


def resample(t, v, grid):
    """(t, v) 를 grid 시각으로 옮긴다. 마지막 값을 유지한다(zero-order hold). 첫 메시지 전은 0."""
    t = np.asarray(t, dtype=float)
    v = np.asarray(v, dtype=float)
    idx = np.searchsorted(t, grid, side='right') - 1
    out = np.where(idx >= 0, v[np.clip(idx, 0, len(v) - 1)], 0.0)
    return out


def odom_sign(cmd_v, odom_v, min_speed=0.1):
    """명령이 앞으로(+)일 때 odom 이 대부분 + 면 +1, − 면 −1, 판단할 수 없으면 0.

    odom 이 − 로 나오면 AEB 의 min_ttc 가 inf 가 되어 AEB 가 꺼진다.
    """
    moving = (np.asarray(cmd_v) > min_speed) & (np.abs(odom_v) > min_speed / 2)
    if moving.sum() < 10:
        return 0
    return int(np.sign(np.median(np.asarray(odom_v)[moving])))


def response_lag(grid, cmd_v, odom_v, max_lag_s=1.5):
    """odom 이 명령을 몇 초 늦게 따라가는지. 상관이 가장 큰 지연 (초).

    odom 의 부호는 맞춰서 넣는다 (odom_sign 을 곱한다).
    """
    dt = grid[1] - grid[0]
    c = np.asarray(cmd_v) - np.mean(cmd_v)
    o = np.asarray(odom_v) - np.mean(odom_v)
    lags = np.arange(int(max_lag_s / dt) + 1)
    scores = [np.dot(c[:len(c) - k], o[k:]) for k in lags]
    return float(lags[int(np.argmax(scores))] * dt)


def tracking_ratio(grid, cmd_v, odom_v, lag_s, min_speed=0.2, steady_s=1.0, tol=0.05):
    """명령이 steady_s 이상 거의 일정할 때(±tol) odom ÷ 명령의 중앙값. 1 이면 잘 따라간다.

    ERPM 게인이 틀리면 1 에서 벗어난다. 단, odom 도 ERPM 에서 계산하므로 이 값은
    "VESC 가 명령한 ERPM 을 내는가"만 본다. 실제 거리는 바닥 표시(타일)로 따로 잰다.
    """
    dt = grid[1] - grid[0]
    k = int(round(lag_s / dt))
    c = np.asarray(cmd_v)[:len(cmd_v) - k] if k else np.asarray(cmd_v)
    o = np.asarray(odom_v)[k:]
    n = max(int(steady_s / dt), 1)
    ok = np.zeros(len(c), dtype=bool)
    for i in range(n, len(c)):
        w = c[i - n:i + 1]
        ok[i] = w.min() > min_speed and w.max() - w.min() <= 2 * tol
    if ok.sum() < 5:
        return float('nan')
    return float(np.median(o[ok] / c[ok]))


def stall_events(grid, cmd_v, odom_v, min_cmd=0.1, still=0.05, min_dur_s=0.3):
    """명령은 min_cmd 이상인데 |odom| < still 이 min_dur_s 넘게 이어진 구간.

    Returns:
        [(시작 s, 끝 s, 그동안 평균 명령 m/s), ...]
    """
    stuck = (np.asarray(cmd_v) >= min_cmd) & (np.abs(odom_v) < still)
    events, start = [], None
    for i, s in enumerate(np.append(stuck, False)):
        if s and start is None:
            start = i
        elif not s and start is not None:
            if grid[i - 1] - grid[start] >= min_dur_s:
                events.append((float(grid[start]), float(grid[i - 1]),
                               float(np.mean(cmd_v[start:i]))))
            start = None
    return events


def scan_to_cmd_latency(scan_stamps, cmd_times, max_latency_s=0.5):
    """스캔마다 "찍힌 뒤 몇 초 만에 첫 명령이 나왔나" 를 구한다.

    scan_stamps 는 /scan 의 header.stamp, cmd_times 는 /ackermann_cmd 를 받은 시각이다.
    두 시각은 같은 시계여야 한다 (차에서 녹화하거나, 차에서 실시간으로 잰다).

    스캔마다 그 뒤에 처음 나온 명령과 짝을 짓는다. 명령마다 최근 스캔을 찾으면 안 된다.
    감시 타이머가 같은 명령을 다시 낸 것까지 세서 지연이 부풀려진다.
    다음 스캔이 오기 전에 명령이 없거나 차이가 max_latency_s 보다 크면(스캔만 있고
    자율주행 명령이 없는 구간) 버린다.

    Args:
        scan_stamps: (N,) 초. 정렬돼 있지 않아도 된다.
        cmd_times: (M,) 초. 정렬돼 있지 않아도 된다.
        max_latency_s: 이보다 큰 값은 짝이 아닌 것으로 본다

    Returns:
        (K,) 초, K <= N. 각 스캔의 지연
    """
    scans = np.sort(np.asarray(scan_stamps, dtype=float))
    cmds = np.sort(np.asarray(cmd_times, dtype=float))
    if scans.size == 0 or cmds.size == 0:
        return np.empty(0)
    idx = np.searchsorted(cmds, scans, side='left')
    has_cmd = idx < cmds.size
    first = cmds[np.minimum(idx, cmds.size - 1)]
    next_scan = np.append(scans[1:], np.inf)
    ok = has_cmd & (first < next_scan) & (first - scans <= max_latency_s)
    return first[ok] - scans[ok]


def latency_summary(lat):
    """지연 배열을 요약한다. 비어 있으면 n=0 과 nan."""
    lat = np.asarray(lat, dtype=float)
    if lat.size == 0:
        return {'n': 0, 'mean': np.nan, 'p50': np.nan, 'p95': np.nan, 'max': np.nan}
    return {'n': int(lat.size), 'mean': float(lat.mean()),
            'p50': float(np.percentile(lat, 50)), 'p95': float(np.percentile(lat, 95)),
            'max': float(lat.max())}
