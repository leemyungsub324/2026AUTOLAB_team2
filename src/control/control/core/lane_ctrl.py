"""차선 추종: waypoint 선택과 pure pursuit 조향. rclpy import 금지.

담당
- select_path: 구현 완료 (총괄). 모델 경로와 고전 경로 중 하나를 고른다.
- pure_pursuit: 카메라 담당

waypoint 는 후륜축 기준이다. x 전방, y 왼쪽 + (m). 조향각도 왼쪽이 + 이다.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class LaneCtrlParams:
    """lane_follow 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    wheelbase: float         # m, 앞뒤 차축 사이의 거리. vesc.yaml 의 wheelbase 와 같아야 한다
    lookahead_m: float       # m, pure pursuit 목표점까지의 거리
    max_steer_deg: float     # 조향각 제한
    speed: float             # m/s, 차선 구간 주행 속도
    lost_hold_s: float       # s, 차선을 잃어도 마지막 조향으로 계속 갈 시간
    lost_speed: float        # m/s, 차선을 잃었을 때의 속도
    use_model: bool          # false면 모델 출력을 무시하고 고전 경로만 쓴다
    model_timeout_s: float   # s, 모델 출력이 이보다 오래되면 쓰지 않는다
    max_model_dev_m: float   # m, 모델과 고전 waypoint 가 이보다 벌어지면 고전을 쓴다


def select_path(classic, model, params):
    """모델 경로와 고전 경로 중 이번 프레임에 따라갈 것을 고른다.

    고전 검출이 심판이다. 고전이 차선을 못 찾았으면 모델만으로는 달리지 않는다.
    둘 다 있으면 같은 순번의 waypoint 끼리 비교해서, 가장 크게 벌어진 거리가
    max_model_dev_m 이내일 때만 모델을 쓴다.

    Args:
        classic: (xs, ys) 또는 None (고전 검출이 차선을 못 찾음)
        model: (xs, ys) 또는 None (모델 출력이 없거나 오래됨)
        params: LaneCtrlParams

    Returns:
        (xs, ys, source): source 는 'model' 또는 'classic'. 따라갈 경로가 없으면 None.
    """
    if classic is None:
        return None
    classic_xy = np.column_stack(classic)
    if params.use_model and model is not None:
        model_xy = np.column_stack(model)
        if model_xy.shape == classic_xy.shape and np.all(np.isfinite(model_xy)):
            deviation = np.linalg.norm(model_xy - classic_xy, axis=1).max()
            if deviation <= params.max_model_dev_m:
                return model_xy[:, 0], model_xy[:, 1], 'model'
    return classic_xy[:, 0], classic_xy[:, 1], 'classic'


def pure_pursuit(xs, ys, lookahead, wheelbase, max_steer):
    """waypoint 들로 조향각을 구한다. (담당: 카메라)

    방법 (수업 camsim/pure_pursuit.py 와 같은 식)
    1. 목표점: 후륜축에서의 거리 hypot(x, y) 가 lookahead 에 가장 가까운 waypoint.
    2. 그 점까지의 거리를 L 이라 하면 곡률 κ = 2·y / L²
    3. 조향각 δ = atan(wheelbase × κ), ±max_steer 안으로 자른다.

    부호: 목표점이 왼쪽(y +)이면 왼쪽(+)으로 꺾는다.

    Args:
        xs, ys: 같은 길이의 배열 (m). 비어 있지 않다.
        lookahead: 목표점까지의 거리 (m)
        wheelbase: 축간 거리 (m)
        max_steer: 조향각 제한 (rad)

    Returns:
        float: 조향각 (rad), 왼쪽 +
    """
    xs, ys = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
    i = int(np.argmin(np.abs(np.hypot(xs, ys) - lookahead)))
    curvature = 2.0 * ys[i] / (xs[i] ** 2 + ys[i] ** 2)
    return float(np.clip(np.arctan(wheelbase * curvature), -max_steer, max_steer))



@dataclass(frozen=True)
class TurnHoldParams:
    """코너 조향 붙잡기 (turn_hold). lane_follow 노드가 LaneCtrlParams 와 같이 읽는다. 값은 bringup/config/*.yaml."""

    turn_side: str            # none | left | right. 카메라 구간 코너가 꺾는 쪽 (course_ccw → left, course_cw → right)
    turn_min_deg: float       # 이 이상 그쪽으로 꺾는 프레임을 "코너 프레임" 으로 본다
    turn_confirm_n: int       # 코너 프레임이 turn_confirm_s 안에 이만큼 나와야 붙잡기 시작 (한 장짜리 잡음은 무시)
    turn_confirm_s: float     # s
    turn_release_dps: float   # deg/s, 붙잡는 동안 조향이 풀리는 가장 빠른 속도
    turn_hold_s: float        # s, 마지막 코너 프레임 뒤 이만큼만 붙잡는다


@dataclass(frozen=True)
class TurnHoldState:
    strong_t: tuple = ()          # 최근 코너 프레임 시각 (turn_confirm_s 안)
    last_strong_t: float = -np.inf
    active: bool = False
    out_deg: float = 0.0          # 직전 출력 조향 (deg, 꺾는 쪽 +)
    t: float = -np.inf            # 직전 프레임 시각


TURN_SIDES = {'none': 0.0, 'left': 1.0, 'right': -1.0}


def turn_hold(steer, now, state, p):
    """코너에서 맞는 경로와 틀린 경로가 프레임마다 번갈아 나올 때 맞는 쪽(꺾는 쪽)을 붙잡는다.

    1217_1419 44.4~44.6 s: 카메라 구간 왼쪽 코너에서 고전 경로의 조향이 +19, −1, +24, −4, +25, 0° 로 한 장씩 번갈아 나왔다.
    서보가 못 따라가 덜 꺾었고, 그 사이 코너 뒤 테이프가 시야에서 빠져 0° 경로로 굳었다 (사람이 정지). 1421 28 s 도 같다.
    코스 방향을 알면 카메라 구간 코너는 모두 같은 쪽(turn_side)으로 꺾는다. 그래서 코너마다 따로 맞추지 않고 이렇게 한다.
    - 그쪽으로 turn_min_deg 이상 꺾는 프레임이 turn_confirm_s 안에 turn_confirm_n 장 나오면 붙잡기 시작한다.
    - 붙잡는 동안 조향은 turn_release_dps 보다 빨리 풀리지 않는다. 더 꺾는 것과 반대쪽으로 가는 프레임이 이 속도보다
      느리게 풀리는 것은 그대로 따른다.
    - 마지막 코너 프레임 뒤 turn_hold_s 가 지나면 놓는다.

    Args:
        steer: 이번 프레임 pure_pursuit 조향 (rad, 왼쪽 +)
        now: 시각 (s)
        state: TurnHoldState (처음에는 TurnHoldState())
        p: TurnHoldParams

    Returns:
        (조향 rad, 새 state)
    """
    if p.turn_side not in TURN_SIDES:
        raise ValueError(f'turn_side 는 {tuple(TURN_SIDES)} 중 하나: {p.turn_side!r}')
    side = TURN_SIDES[p.turn_side]
    if side == 0.0:
        return steer, state
    u = side * float(np.degrees(steer))
    strong_t = tuple(t for t in state.strong_t if now - t <= p.turn_confirm_s)
    last_strong_t, active = state.last_strong_t, state.active
    if u >= p.turn_min_deg:
        strong_t += (now,)
        if len(strong_t) >= p.turn_confirm_n:
            active, last_strong_t = True, now
    if active and now - last_strong_t > p.turn_hold_s:
        active = False
    out = u
    if active:
        dt = max(now - state.t, 0.0) if np.isfinite(state.t) else 0.0
        out = max(u, state.out_deg - p.turn_release_dps * dt)
    return float(np.radians(side * out)), TurnHoldState(strong_t, last_strong_t, active, out, now)
