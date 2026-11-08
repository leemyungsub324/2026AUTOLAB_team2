"""차선 추종 조향. rclpy import 금지. (담당: 팀원 C)"""
from dataclasses import dataclass


@dataclass(frozen=True)
class LaneCtrlParams:
    """lane_follow 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    k_lateral: float      # 횡방향 오차 게인 (rad/m)
    k_heading: float      # 방향 오차 게인 (rad/rad)
    max_steer_deg: float  # 조향각 제한
    speed: float          # m/s, 차선 구간 주행 속도
    lost_hold_s: float    # s, 차선을 잃어도 마지막 조향으로 계속 갈 시간
    lost_speed: float     # m/s, 차선을 잃었을 때의 속도


def lane_steer(lateral_error, heading_error, params):
    """차선 오차로 조향각을 구한다. (담당: 팀원 C)

    steer = −(k_lateral × lateral_error + k_heading × heading_error)

    부호: lateral_error 가 + 이면 차가 왼쪽에 있으므로 오른쪽(−)으로 꺾는다.
    heading_error 가 + 이면 차가 반시계로 돌아 있으므로 역시 오른쪽(−)으로 꺾는다.
    결과는 ±max_steer_deg 안으로 자른다.

    Args:
        lateral_error: m, 왼쪽 +
        heading_error: rad, 반시계 +
        params: LaneCtrlParams

    Returns:
        float: 조향각 (rad), 왼쪽 +
    """
    raise NotImplementedError('lane_steer: 팀원 C 구현 필요')
