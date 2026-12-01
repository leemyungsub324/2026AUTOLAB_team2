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
