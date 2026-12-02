"""경로 추종: local_planner 가 낸 목표점을 조향각과 속도로 바꾼다. rclpy import 금지.

gap_follow, wall_follow 두 노드가 이 파일의 track 함수를 같이 쓴다. 두 노드는 파라미터만 다르다.
입력 목표점은 후륜축(base_link) 기준이다. x 전방, y 왼쪽 + (m). 조향각도 왼쪽이 + 이다.

담당
- PID: 라이다 (Lab 3)
- speed_from_front, speed_from_steer: 하드웨어·컨트롤
- pure_pursuit_steer, track: 구현 완료 (총괄)
"""
from dataclasses import dataclass
from typing import List

import numpy as np


@dataclass(frozen=True)
class TrackParams:
    """gap_follow, wall_follow 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    steer_mode: str                # 'angle' | 'pursuit' | 'pid'. 아래 track 함수 설명 참고
    max_steer_deg: float           # 조향각 제한
    wheelbase: float               # m, 축간 거리 (pursuit). vesc.yaml 의 wheelbase 와 같다
    lidar_x: float                 # m, base_link → LiDAR 전방 거리 (angle, pursuit). planner 와 같은 값
    pursuit_max_dist: float        # m, LiDAR 에서 목표점이 이보다 멀면 같은 방향 이 거리의 점을 쓴다
    kp: float                      # pid
    ki: float
    kd: float
    i_limit: float                 # 적분항 크기 제한
    min_speed: float               # m/s, clearance <= slow_dist 일 때
    max_speed: float               # m/s, clearance >= fast_dist 일 때
    slow_dist: float               # m
    fast_dist: float               # m
    steer_breaks_deg: List[float]  # 조향각 속도 구간 경계. 오름차순. 예: [10, 20]
    speeds: List[float]            # m/s, 경계보다 1개 많다. 예: [1.0, 0.7, 0.4]
    lost_speed: float              # m/s, 따라갈 경로가 없을 때 (valid=False). 0이면 멈춘다


class PID:
    """이산 PID 제어기. (담당: 라이다)

    u = kp·e + ki·∫e dt + kd·de/dt
    - 적분항 ki·∫e dt 의 크기는 i_limit 으로 제한한다. (windup 방지)
    - dt <= 0 이면(첫 프레임 등) 적분과 미분을 건너뛰고 kp·e 만 낸다.
    """

    def __init__(self, kp, ki, kd, i_limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.i_limit = i_limit
        self.reset()

    def step(self, error, dt):
        """오차 하나를 넣어 제어 입력을 돌려준다. 다음 호출을 위해 상태를 저장한다."""
        if dt <= 0.0:
            self._prev_error = error
            return self.kp * error

        # 적분: ki·∫e dt 가 ±i_limit 을 넘지 않도록 적분 상태 자체를 묶는다 (windup 방지).
        self._integral += error * dt
        if self.ki != 0.0:
            bound = self.i_limit / abs(self.ki)
            self._integral = float(np.clip(self._integral, -bound, bound))

        # 미분: 이전 오차가 없으면(첫 호출, reset 직후) 0으로 둔다.
        derivative = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        self._prev_error = error

        return self.kp * error + self.ki * self._integral + self.kd * derivative

    def reset(self):
        """적분값과 이전 오차를 지운다."""
        self._integral = 0.0
        self._prev_error = None


def speed_from_front(front_dist, min_speed, max_speed, slow_dist, fast_dist):
    """전방 거리로 속도를 정한다. (담당: 하드웨어·컨트롤)

    front_dist <= slow_dist 이면 min_speed, front_dist >= fast_dist 이면 max_speed,
    그 사이는 직선으로 잇는다. (np.interp)
    """
    # TODO(컨트롤 담당): 임시 구현. 담당자 버전이 오면 교체한다.
    if not np.isfinite(front_dist):
        return float(max_speed)  # 정면에 아무것도 안 보이면 뚫린 것으로 본다
    return float(np.interp(front_dist, [slow_dist, fast_dist], [min_speed, max_speed]))


def speed_from_steer(steer, table):
    """조향각 구간별 속도를 고른다. (담당: 하드웨어·컨트롤)

    table = ([10°, 20°를 rad로], [1.0, 0.7, 0.4]) 이면
        |steer| < 10°          → 1.0
        10° <= |steer| < 20°   → 0.7
        20° <= |steer|         → 0.4

    Args:
        steer: 조향각 (rad). 왼쪽/오른쪽을 구분하지 않는다.
        table: (breaks, speeds). breaks는 오름차순 rad, len(speeds) == len(breaks) + 1

    Returns:
        float: 속도 (m/s)
    """
    # TODO(컨트롤 담당): 임시 구현. 담당자 버전이 오면 교체한다.
    breaks, speeds = table
    i = int(np.searchsorted(np.asarray(breaks, dtype=float), abs(steer), side='right'))
    return float(speeds[i])


def pure_pursuit_steer(r, angle, wheelbase, lidar_x, max_dist):
    """LiDAR 기준 목표점(거리 r, 각도 angle)을 pure pursuit 조향각으로 바꾼다.

    1. 목표점이 max_dist 보다 멀면 같은 방향으로 max_dist 인 점을 쓴다 (lookahead 상한).
    2. LiDAR 좌표 → base_link(후륜축) 좌표: x = lidar_x + r·cos(angle), y = r·sin(angle).
    3. 후륜축에서 목표점을 지나는 원호: 곡률 κ = 2y / (x² + y²), 조향각 δ = atan(wheelbase·κ).

    목표점 각도를 그대로 조향각으로 쓰면 가까운 점이든 먼 점이든 똑같이 꺾는다.
    pure pursuit 은 먼 목표점에는 덜, 가까운 목표점에는 더 꺾고, 축간 거리와 LiDAR 위치가 들어간다.
    """
    d = min(float(r), float(max_dist))
    x = lidar_x + d * np.cos(angle)
    y = d * np.sin(angle)
    return float(np.arctan(wheelbase * 2.0 * y / (x * x + y * y)))


def track(valid, xs, ys, clearance, pid, dt, p):
    """목표점 하나로 (조향각, 속도)를 계산한다.

    목표점은 xs, ys 의 마지막 점이다 (후륜축 기준).
    1. valid=False 면 (0, lost_speed). PID 는 건드리지 않는다.
    2. 목표점이 후륜축 옆이나 뒤(x <= 0)면 그쪽으로 최대 조향한다. PID 는 건드리지 않는다.
       wall planner 가 코너에서 이렇게 준다.
    3. 아니면 steer_mode 에 따라 조향각을 구하고 ±max_steer_deg 로 자른다.
       - 'angle':   LiDAR 에서 본 목표점 각도를 그대로 조향각으로 쓴다
       - 'pursuit': pure_pursuit_steer
       - 'pid':     PID(목표점의 y). y 는 중앙선까지의 옆 거리라서 wall 의 center_error 와 같다
    4. 속도 = min(speed_from_front(clearance), speed_from_steer(조향각)).
       한쪽 규칙만 쓰려면 다른 쪽이 항상 더 빠르도록 파라미터를 둔다.

    Args:
        valid: 따라갈 경로가 있는가
        xs, ys: 경로 점 (m). valid 면 비어 있지 않다
        clearance: 정면으로 비어 있는 거리 (m). inf 가능
        pid: PID 객체 ('pid' 모드가 아니면 쓰지 않는다)
        dt: 이전 경로와의 시간 차 (s). 첫 프레임은 0
        p: TrackParams
    """
    if not valid:
        return 0.0, float(p.lost_speed)

    x, y = float(xs[-1]), float(ys[-1])
    max_steer = np.radians(p.max_steer_deg)
    if x <= 0.0:
        steer = float(np.copysign(max_steer, y))
    else:
        if p.steer_mode == 'angle':
            raw = np.arctan2(y, x - p.lidar_x)
        elif p.steer_mode == 'pursuit':
            raw = pure_pursuit_steer(
                np.hypot(x - p.lidar_x, y), np.arctan2(y, x - p.lidar_x),
                p.wheelbase, p.lidar_x, p.pursuit_max_dist)
        elif p.steer_mode == 'pid':
            raw = pid.step(y, dt)
        else:
            raise ValueError(f"steer_mode must be 'angle', 'pursuit' or 'pid', got {p.steer_mode!r}")
        steer = float(np.clip(raw, -max_steer, max_steer))

    speed = min(
        speed_from_front(clearance, p.min_speed, p.max_speed, p.slow_dist, p.fast_dist),
        speed_from_steer(steer, (np.radians(p.steer_breaks_deg), p.speeds)))
    return steer, speed
