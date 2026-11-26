"""주행 모드 전환 규칙 (feat/reactive). rclpy import 금지.

use_wall: false (기본, 11/26 결정): 전 구간을 /scan_int(LiDAR + 카메라 테이프) 위의 GAP 하나로 달린다.
    시뮬레이터에서 WALL 은 급한 굽은 곳과 90° 테이프 코너를 넘지 못했고, GAP 은 통과했다.
use_wall: true: 예전처럼 WALL 로 달리다 장애물이 있을 때만 GAP.
어느 쪽이든 LANE 은 local_grid 가 죽어서 /scan_int 가 끊겼을 때만 쓰는 백업이다.
"""
from dataclasses import dataclass
from enum import Enum


class Mode(str, Enum):
    LANE = 'LANE'
    WALL = 'WALL'
    GAP = 'GAP'
    STOP = 'STOP'


@dataclass(frozen=True)
class Observation:
    """스캔 한 장에서 얻은 판단 재료."""

    obstacle_ahead: bool      # 전방 통로 안에 장애물이 있다 (실제 LiDAR)
    obstacle_alongside: bool  # 장애물이 아직 차 옆에 있다
    grid_alive: bool          # /scan_int 가 제때 오고 있다


class ModeFSM:
    """WALL, GAP, LANE 사이의 전환. STOP(AEB)은 여기가 아니라 manager.py 에서 처리한다.

    모든 전환은 같은 조건이 N프레임 연속일 때만 일어난다. 조건이 한 번이라도 깨지면
    그 전환의 카운터는 0으로 돌아간다. 그래서 경계에서 모드가 깜빡이지 않는다.
    규칙은 위에서부터 본다. /scan_int 가 끊기면 장애물보다 먼저 LANE 으로 간다
    (WALL, GAP 둘 다 /scan_int 로 달리므로 명령이 끊긴다).
    """

    def __init__(self, initial, n_obstacle, n_clear, n_grid_lost, n_grid_back, use_wall=True):
        self.mode = initial
        if not use_wall:
            self._rules = {
                Mode.GAP: [(Mode.LANE, n_grid_lost, lambda o: not o.grid_alive)],
                Mode.LANE: [(Mode.GAP, n_grid_back, lambda o: o.grid_alive)],
            }
            self._counts = {}
            return
        self._rules = {
            Mode.WALL: [
                (Mode.LANE, n_grid_lost, lambda o: not o.grid_alive),
                (Mode.GAP, n_obstacle, lambda o: o.obstacle_ahead),
            ],
            # 옆의 장애물이 벽 거리를 왜곡하므로, 완전히 지나간 뒤에야 WALL로 돌아간다.
            Mode.GAP: [
                (Mode.LANE, n_grid_lost, lambda o: not o.grid_alive),
                (Mode.WALL, n_clear,
                 lambda o: not o.obstacle_ahead and not o.obstacle_alongside),
            ],
            Mode.LANE: [
                (Mode.WALL, n_grid_back, lambda o: o.grid_alive),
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
