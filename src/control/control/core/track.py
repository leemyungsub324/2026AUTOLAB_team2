"""글로벌 경로 추종 (GB_TRACK): 경로 점 찾기, lookahead, 구간 속도 배율, 상태 계산. rclpy import 금지.

ForzaETH 의 pure pursuit 제어기와 sector_tuner 를 단순하게 옮겼다.
조향은 lane_ctrl.pure_pursuit (카메라 담당)를 그대로 쓴다. 경로 점을 차 좌표로 옮겨 넘기면
차선 waypoint 와 같은 문제가 된다.

좌표: 경로는 map 좌표, 차 위치 pose = (x, y, yaw) 는 map 에서의 base_link (후륜축).
"""
from dataclasses import dataclass
from typing import List

import numpy as np

from control.core.lane_ctrl import pure_pursuit


@dataclass(frozen=True)
class TrackParams:
    """track_follow 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    map_frame: str
    base_frame: str               # base_link (시뮬레이터: ego_racecar/base_link)
    odom_topic: str               # 지금 속도 (lookahead 계산). EKF 출력 /odometry/filtered 또는 /odom
    control_rate_hz: float
    wheelbase: float              # m, vesc.yaml 과 같다
    max_steer_deg: float
    lookahead_time_s: float       # lookahead = 속도 × 이 시간 을 아래 범위로 자른다
    lookahead_min_m: float
    lookahead_max_m: float        # safe 1.5, fast 1.75 (lane_follow.lookahead_m 과 같은 값)
    search_window: int            # 가까운 점을 찾을 때 지난번 점 앞뒤로 볼 점 수
    speed_scale: float            # 경로 속도 전체에 곱한다 (safe 는 낮게)
    sector_starts_m: List[float]  # 구간 시작 호길이 (m). 오름차순, 첫 값 0
    sector_scales: List[float]    # 구간별 속도 배율. sector_starts_m 과 길이가 같다
    min_speed: float              # m/s, 이보다 느린 명령은 이 값으로 올린다
    blocked_half_width_m: float   # 경로 양옆 이 거리 안의 LiDAR 점은 "경로 위의 장애물"
    blocked_ahead_m: float        # 차 앞 이 길이의 경로만 본다
    lane_timeout_s: float         # 이보다 오래된 /lane_state 는 camera_dev 계산에 쓰지 않는다


def to_car(points, pose):
    """map 좌표 (N, 2) → 차 좌표 (x 전방, y 왼쪽)."""
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    d = np.asarray(points, dtype=float).reshape(-1, 2) - [x, y]
    return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])


def nearest_index(path_xy, pos, hint, window):
    """가장 가까운 경로 점. hint 가 있으면 그 앞뒤 window 개만 본다 (경로가 겹치는 곳에서 튀지 않게).

    닫힌 고리라 인덱스는 n 에서 0 으로 넘어간다.
    """
    n = len(path_xy)
    idx = np.arange(n) if hint is None or window >= n else (hint + np.arange(-window, window + 1)) % n
    d = np.hypot(*(path_xy[idx] - np.asarray(pos)[:2]).T)
    return int(idx[np.argmin(d)])


def lookahead(speed, p):
    return float(np.clip(speed * p.lookahead_time_s, p.lookahead_min_m, p.lookahead_max_m))


def ahead_slice(n, start, s, length, total):
    """start 부터 호길이 length 안의 인덱스 (고리를 넘어간다)."""
    rel = (s - s[start]) % total
    order = np.argsort(rel, kind='stable')
    return order[rel[order] <= length]


def lateral_error(path_xy, idx, pos):
    """경로 점 idx 의 접선 기준 차의 옆 거리. 차가 경로 왼쪽이면 +."""
    n = len(path_xy)
    t = path_xy[(idx + 1) % n] - path_xy[(idx - 1) % n]
    t = t / max(np.linalg.norm(t), 1e-9)
    d = np.asarray(pos)[:2] - path_xy[idx]
    return float(t[0] * d[1] - t[1] * d[0])


def sector_scale(s_now, starts, scales):
    """지금 호길이가 속한 구간의 배율."""
    i = int(np.searchsorted(starts, s_now, side='right')) - 1
    return float(scales[max(i, 0)])


def target_speed(v_path, s_now, p):
    v = v_path * p.speed_scale * sector_scale(s_now, p.sector_starts_m, p.sector_scales)
    return max(float(v), p.min_speed)


def within(points_car, length):
    """차 좌표 점 중 앞쪽(x > 0)이고 length 안의 것."""
    pts = np.asarray(points_car).reshape(-1, 2)
    return pts[(pts[:, 0] > 0.0) & (np.hypot(pts[:, 0], pts[:, 1]) <= length)]


def path_blocked(scan_xy_car, path_car_ahead, half_width):
    """차 좌표의 LiDAR 점 중 하나라도 앞쪽 경로에서 half_width 안에 있으면 True.

    경로는 벽에서 planner 의 margin 만큼 떨어져 있으므로, half_width < margin 이면 벽은 걸리지 않는다.
    """
    if len(scan_xy_car) == 0 or len(path_car_ahead) == 0:
        return False
    d = np.hypot(scan_xy_car[:, None, 0] - path_car_ahead[None, :, 0],
                 scan_xy_car[:, None, 1] - path_car_ahead[None, :, 1])
    return bool(np.any(d.min(axis=1) <= half_width))


def camera_deviation(lane_xs, lane_ys, path_car_ahead):
    """카메라 차선 중심 waypoint 와 경로(차 좌표)의 최대 거리 (m). waypoint 가 없으면 nan.

    맵 경로는 최소 곡률이라 차선 가운데가 아니다. 그래서 임계값은 planner margin 이 허용하는
    옆 이동(통로 반폭 − margin)보다 크게 잡는다.
    """
    if len(lane_xs) == 0 or len(path_car_ahead) == 0:
        return float('nan')
    wp = np.column_stack([lane_xs, lane_ys])
    d = np.hypot(wp[:, None, 0] - path_car_ahead[None, :, 0], wp[:, None, 1] - path_car_ahead[None, :, 1])
    return float(d.min(axis=1).max())


def track_command(path_xy, s, total, v_path, pose, speed_now, hint, p):
    """한 주기의 조향, 속도, 상태. 조립 함수.

    Returns:
        dict: steer, speed, index, s, lateral_error, ahead (차 좌표의 앞쪽 경로 점들)
    """
    idx = nearest_index(path_xy, pose[:2], hint, p.search_window)
    look = lookahead(max(speed_now, 0.0), p)
    ahead = ahead_slice(len(path_xy), idx, s, max(look * 1.5, p.blocked_ahead_m), total)
    car = to_car(path_xy[ahead], pose)
    front = car[:, 0] > 0.0
    xs, ys = (car[front, 0], car[front, 1]) if front.any() else (car[:, 0], car[:, 1])
    steer = pure_pursuit(xs, ys, look, p.wheelbase, np.radians(p.max_steer_deg))
    return {'steer': steer, 'speed': target_speed(v_path[idx], s[idx], p), 'index': idx,
            's': float(s[idx]), 'lateral_error': lateral_error(path_xy, idx, pose),
            'ahead': car}
