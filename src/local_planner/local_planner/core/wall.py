"""양쪽 벽 중앙 추종의 계획 부분 (Lab 3 응용). rclpy import 금지. (담당: 라이다)

참고: https://github.com/f1tenth/f1tenth_lab3_template
Lab 3과 다른 점: 한쪽 벽까지의 목표 거리 대신 양쪽 벽의 중앙을 따른다.

여기서는 통로 중앙선 위의 목표점과 clearance 만 정한다.
PID, 조향각, 속도는 control 패키지(control/core/tracking.py)가 이 결과로 계산한다.

입력 스캔은 REP-103이다: 각도 0 = 정면, 왼쪽 +. 무효 빔은 NaN.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class WallParams:
    """wall_planner 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    theta_deg: float               # 두 빔 a, b 사이의 각. 0 < θ <= 70
    lookahead: float               # m, Lab 3의 L
    beam_window_deg: float         # 빔 하나 대신 이 폭 안의 중앙값을 쓴다 (드롭아웃 대비)
    max_wall_dist: float           # m, 이보다 먼 벽은 없는 것으로 친다
    half_width: float              # m, 한쪽 벽만 보일 때 그 벽에서 유지할 거리
    corner_front_dist: float       # m, 벽 한쪽이 없고 앞 벽이 이보다 가까우면 코너로 본다
    lidar_x: float                 # m, base_link(후륜축) → LiDAR 전방 거리. mount.yaml 과 맞춘다
    heading_gain: float            # 통로 방향(벽 각도 α)을 목표점에 얼마나 반영할지. 0이면 예전처럼 정면 목표점
    max_heading_deg: float         # 통로 방향의 상한 (드롭아웃으로 α 가 튈 때 대비)


def wall_distance(ranges, angles, side, theta_deg, lookahead, window_deg, max_dist):
    """한쪽 벽까지의 미래 거리와 벽에 대한 각도를 구한다. (담당: 라이다)

    Lab 3의 삼각법 (θ = theta_deg)
        빔 b: 벽 쪽 90°    (왼쪽 +90°, 오른쪽 -90°)
        빔 a: b에서 정면 쪽으로 θ만큼 돌린 빔 (왼쪽 90°-θ, 오른쪽 -90°+θ)
        α = atan2(a·cosθ − b, a·sinθ)
        D(t) = b·cosα
        D(t+1) = D(t) + L·sinα

    α의 부호: 차가 그 벽에서 멀어지는 방향을 보면 +, 벽을 향하면 − 이다.
    (왼쪽 벽이든 오른쪽 벽이든 같다. 그래서 공식이 양쪽에 똑같이 적용된다.)

    인덱스로 각도를 가정하면 안 된다. 항상 angles 배열로 찾는다.
    또 빔 하나만 믿으면 드롭아웃(NaN) 한 번에 벽을 잃는다. 그래서 a, b 는 각각
    목표각 ±window_deg/2 안에서 유효한 값들의 중앙값으로 정한다.
        vals = ranges[np.abs(angles - 목표각) <= np.radians(window_deg) / 2]
        vals = vals[np.isfinite(vals)]

    Args:
        ranges, angles: 같은 길이의 배열 (m, rad)
        side: 'left' 또는 'right'
        theta_deg: a, b 사이의 각 (도)
        lookahead: L (m)
        window_deg: 중앙값을 낼 전체 각도 폭 (도)
        max_dist: 이보다 먼 벽은 없는 것으로 친다 (m)

    Returns:
        (dist, alpha): D(t+1) (m)와 α (rad). 아래 경우는 벽이 없는 것으로 보고 (nan, nan).
        - a나 b의 창 안에 유효한 값이 하나도 없다.
        - b > max_dist 이거나 a > max_dist / cosθ 이다. 반드시 삼각법 전에 검사한다.
          코너에서는 b가 11 m 밖을 보고 a는 앞 벽에 맞는다. 이 값으로 계산하면
          짧은 D가 나와서 "벽이 가깝다"며 엉뚱한 쪽으로 꺾는다.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    theta = np.radians(theta_deg)
    half_window = np.radians(window_deg) / 2.0

    if side == 'left':
        b_angle, a_angle = np.pi / 2.0, np.pi / 2.0 - theta
    elif side == 'right':
        b_angle, a_angle = -np.pi / 2.0, -np.pi / 2.0 + theta
    else:
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")

    def median_near(target):
        vals = ranges[np.abs(angles - target) <= half_window]
        vals = vals[np.isfinite(vals)]
        return float(np.median(vals)) if vals.size else np.nan

    a, b = median_near(a_angle), median_near(b_angle)
    if np.isnan(a) or np.isnan(b):
        return np.nan, np.nan
    # 삼각법 전에 거리 검사. 코너에서 b는 멀리, a는 앞 벽에 맞아 엉터리 D가 나온다.
    if b > max_dist or a > max_dist / np.cos(theta):
        return np.nan, np.nan

    alpha = float(np.arctan2(a * np.cos(theta) - b, a * np.sin(theta)))
    dist_now = b * np.cos(alpha)
    return float(dist_now + lookahead * np.sin(alpha)), alpha


def front_distance(ranges, angles, window_deg):
    """정면까지의 거리. 정면 ±window_deg/2 안 유효 값의 중앙값이고, 없으면 inf 이다.

    조립 함수 plan_walls 가 코너를 판단하고 clearance 를 낼 때 쓴다.
    """
    vals = ranges[np.abs(angles) <= np.radians(window_deg) / 2.0]
    vals = vals[np.isfinite(vals)]
    return float(np.median(vals)) if vals.size else np.inf


def center_error(d_left, d_right, half_width):
    """통로 중앙에 대한 오차를 구한다. (담당: 라이다)

    오차가 + 이면 차가 중앙보다 오른쪽에 있다. 중앙선은 차의 왼쪽(y +)에 있다.
    (주의: LaneState.lateral_error 는 왼쪽이 + 라서 부호 의미가 반대다.)

    - 둘 다 있음: (d_left − d_right) / 2
    - 왼쪽만 있음: d_left − half_width
    - 오른쪽만 있음: half_width − d_right
    - 둘 다 NaN: nan

    Args:
        d_left, d_right: 벽까지의 거리 (m). 벽이 없으면 NaN.
        half_width: 한쪽 벽만 보일 때 유지할 거리 (m)

    Returns:
        float: 오차 (m) 또는 nan
    """
    has_left, has_right = not np.isnan(d_left), not np.isnan(d_right)
    if has_left and has_right:
        return (d_left - d_right) / 2.0
    if has_left:
        return d_left - half_width
    if has_right:
        return half_width - d_right
    return np.nan


def corridor_heading(alpha_left, alpha_right):
    """통로가 차 정면에서 몇 rad 돌아 있는지. 왼쪽이 + 이다. 벽이 하나도 없으면 nan.

    wall_distance 의 α 는 "차가 그 벽에서 멀어지는 방향이면 +" 다.
    - 왼쪽 벽에서 멀어진다 = 차가 통로보다 오른쪽을 본다 = 통로는 왼쪽(+α_left)
    - 오른쪽 벽에서 멀어진다 = 차가 통로보다 왼쪽을 본다 = 통로는 오른쪽(−α_right)
    꺾임 앞에서는 빔 a 가 꺾임을 먼저 본다. 안쪽 벽은 멀어지고(α +) 바깥 벽은 다가와서(α −)
    두 값이 같은 쪽을 가리킨다. 양쪽이 다 보이면 평균, 한쪽만 보이면 그쪽 값이다.
    """
    terms = []
    if not np.isnan(alpha_left):
        terms.append(alpha_left)
    if not np.isnan(alpha_right):
        terms.append(-alpha_right)
    return float(np.mean(terms)) if terms else np.nan


def plan_walls(ranges, angles, p):
    """스캔 하나로 중앙선 위의 목표점과 clearance 를 정한다. 위 함수들을 조립한다.

    목표점은 후륜축(base_link) 기준이다. x 전방, y 왼쪽 + (m).
    - 보통: 통로 중앙선 위, 후륜축에서 reach = lidar_x + lookahead 떨어진 점.
      중앙선은 지금 위치의 중앙 오차 e 만큼 옆에서 시작해 통로 방향 ψ (corridor_heading × heading_gain)
      로 뻗는다. 목표점 = (reach·cosψ, e + reach·sinψ). 꺾임 앞에서 미리 그쪽으로 꺾는다.
      heading_gain = 0 이면 예전 방식: (reach, D(t+1) 로 구한 center_error). 정면의 점이라 꺾임에서 덜 꺾는다.
      center_error 가 + 면 차가 중앙보다 오른쪽이므로 중앙선은 왼쪽(y +)에 있다.
    - 코너: 벽 한쪽이 사라졌고 앞에 벽이 있다. 남은 벽을 따라가면 코너 정면으로 직진하므로,
      사라진 쪽 바로 옆 (x = 0) 을 목표점으로 준다. control 은 옆이나 뒤의 목표점에는 최대로 꺾는다.
      앞에 벽이 없으면 코너가 아니라 파이프가 잠깐 끊긴 곳이다.
    - 양쪽 벽이 다 없으면 valid=False. control 이 곧고 느리게 가며 mode_manager 판단을 기다린다.

    Returns:
        (valid, xs, ys, clearance): xs, ys 는 목표점 하나짜리 배열.
        clearance 는 front_distance (정면에 아무것도 없으면 inf).
    """
    d_left, a_left = wall_distance(
        ranges, angles, 'left', p.theta_deg, p.lookahead, p.beam_window_deg, p.max_wall_dist)
    d_right, a_right = wall_distance(
        ranges, angles, 'right', p.theta_deg, p.lookahead, p.beam_window_deg, p.max_wall_dist)
    clearance = front_distance(ranges, angles, p.beam_window_deg)
    reach = p.lidar_x + p.lookahead

    if np.isnan(d_left) != np.isnan(d_right) and clearance <= p.corner_front_dist:
        side = 1.0 if np.isnan(d_left) else -1.0
        return True, np.array([0.0]), np.array([side * reach]), clearance

    error = center_error(d_left, d_right, p.half_width)
    if np.isnan(error):
        return False, np.empty(0), np.empty(0), clearance
    if p.heading_gain <= 0.0:
        return True, np.array([reach]), np.array([error]), clearance

    limit = np.radians(p.max_heading_deg)
    psi = float(np.clip(p.heading_gain * corridor_heading(a_left, a_right), -limit, limit))
    # wall_distance 는 lookahead 만큼 앞의 거리 D(t+1) = D(t) + L·sinα 를 준다. 중앙선의 시작점은
    # 지금 위치의 오차라야 하므로 D(t) 로 되돌린다. 앞쪽 변화는 ψ 가 맡는다.
    now_left = d_left - p.lookahead * np.sin(a_left)
    now_right = d_right - p.lookahead * np.sin(a_right)
    e_now = center_error(now_left, now_right, p.half_width)
    return (True, np.array([reach * np.cos(psi)]), np.array([e_now + reach * np.sin(psi)]),
            clearance)
