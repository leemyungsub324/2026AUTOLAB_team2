"""주행 모드 전환 규칙 (docs/mission_plan.md 3절). rclpy import 금지."""
from dataclasses import dataclass
from enum import Enum


class Mode(str, Enum):
    LANE = 'LANE'
    WALL = 'WALL'
    GAP = 'GAP'
    STOP = 'STOP'
    RECOVER = 'RECOVER'  # AEB 교착에서 짧게 후진 중 (core/recover.py). FSM 전환에는 쓰지 않는다


@dataclass(frozen=True)
class Observation:
    """스캔 한 장과 차선 상태에서 얻은 판단 재료."""

    obstacle_ahead: bool      # 전방 통로 안에 장애물이 있다
    obstacle_alongside: bool  # 장애물이 아직 차 옆에 있다
    left_wall: bool
    right_wall: bool
    lane_valid: bool


class ModeFSM:
    """LANE, WALL, GAP 사이의 전환. STOP(AEB)은 여기가 아니라 manager.py 에서 처리한다.

    모든 전환은 같은 조건이 N프레임 연속일 때만 일어난다. 조건이 한 번이라도 깨지면
    그 전환의 카운터는 0으로 돌아간다. 그래서 경계에서 모드가 깜빡이지 않는다.
    """

    def __init__(self, initial, n_obstacle, n_clear, n_lane, n_walls):
        self.mode = initial
        self._rules = {
            Mode.WALL: [
                (Mode.GAP, n_obstacle, lambda o: o.obstacle_ahead),
                (Mode.LANE, n_lane,
                 lambda o: o.lane_valid and not o.left_wall and not o.right_wall),
            ],
            # 옆의 박스가 벽 거리를 왜곡하므로, 완전히 지나간 뒤에야 WALL로 돌아간다.
            Mode.GAP: [
                (Mode.WALL, n_clear,
                 lambda o: not o.obstacle_ahead and not o.obstacle_alongside),
            ],
            Mode.LANE: [
                (Mode.WALL, n_walls, lambda o: o.left_wall and o.right_wall),
            ],
        }
        self._counts = {}

    def step(self, obs):
        """관측 하나를 반영하고 현재 모드를 돌려준다."""
        for target, frames_needed, condition in self._rules[self.mode]:
            count = self._counts.get(target, 0) + 1 if condition(obs) else 0
            self._counts[target] = count
            if count >= frames_needed:
                self.mode = target
                self._counts.clear()
                break
        return self.mode
