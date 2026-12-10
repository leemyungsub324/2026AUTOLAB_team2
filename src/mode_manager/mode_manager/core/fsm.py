"""주행 모드 전환 규칙 (docs/mission_plan.md 3절). rclpy import 금지."""
from dataclasses import dataclass
from enum import Enum
from typing import Optional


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
    walls_ahead: bool = False  # 앞쪽 좌우 양쪽에 가까운 벽(덕트 입구). observe.walls_ahead
    # 코스 기억(/course_remaining)이 아는 덕트 출구 구간인가. None 이면 모른다 → 보험 규칙 (manager.exit_zone)
    exit_zone: Optional[bool] = None
    # WALL → GAP 에 쓰는 "새로 다가오는 앞 장애물" (통로 안 가장 가까운 점이 obstacle_min_x 보다 앞). None 이면 obstacle_ahead.
    # GAP 에서 나갈 때(CLEAR)는 걸러지지 않은 obstacle_ahead 를 본다: 0.8 m 안으로 들어온 박스로 GAP 이 끝나면 안 된다
    obstacle_new: Optional[bool] = None


# 근거 카운터 이름. 각각 "조건이 연속 몇 번 참이었나" 이다.
OBSTACLE, CLEAR, LANE_SEEN, WALLS, LANE_LOST = 'obstacle', 'clear', 'lane', 'walls', 'lane_lost'


class ModeFSM:
    """LANE, WALL, GAP 사이의 전환. STOP(AEB)은 여기가 아니라 manager.py 에서 처리한다.

    우선순위 중재 (2026-12-08). WALL 이 기본이고, 그 위에 LANE, 맨 위에 GAP 이 있다.
    - 아래 모드 → 위 모드는 근거가 차면 넘어간다. WALL → GAP, WALL → LANE, GAP → LANE (WALL 을 거쳐 같은 스캔에).
    - 위 모드 → 아래 모드는 그 모드의 "WALL 반환 조건" 으로만 간다. GAP → WALL, LANE → WALL.
    - LANE → GAP 은 없다. 장애물은 덕트 안에만 있고(1203 bag 의 GAP 11번 모두 덕트 안), 열린 곳에서 gap_follow 는
      가장 깊은 틈(대개 트랙 밖)을 고른다. 차선 구간의 위험은 AEB 와 steer_guard 가 맡는다.

    근거 카운터는 지금 모드와 상관없이 매 스캔 센다. 그래서 GAP 에서 나와 WALL 이 된 그 스캔에 차선 근거가
    이미 차 있으면 바로 LANE 이 된다 (차선 구간의 WALL 은 벽이 없으면 곧게 가서 트랙 밖으로 나간다).
    조건이 한 번이라도 깨지면 그 카운터는 0 으로 돌아간다. 모드가 바뀌면 차선 카운터만 남기고 지운다.

    WALL → LANE 의 차선 근거는 두 가지다.
    - 출구를 알 때 (exit_zone True/False, planner:=dwa 코스 기억): 차선 + 출구 구간, n_lane_zone 번.
      덕트 안의 노란 마커(덕트 위치 표시 5 cm 테이프)가 차선으로 잡혀도 출구 밖이면 무시한다.
    - 모를 때 (exit_zone None, 시뮬·wall_gap·코스 기억 시작 전): 예전처럼 차선 + 양쪽 벽 없음, n_lane 번.
    출구 구간에서는 벽이 아직 보일 때 LANE 에 들어가므로, LANE → WALL 의 양쪽 벽 규칙은 들어온 뒤
    양쪽 벽이 한 번이라도 안 보인 다음부터 센다 (안 그러면 출구에서 바로 WALL 로 되돌아간다).
    """

    def __init__(self, initial, n_obstacle, n_clear, n_lane, n_walls, n_lane_lost, n_lane_zone):
        self.mode = initial
        self.n_obstacle, self.n_clear, self.n_lane = n_obstacle, n_clear, n_lane
        self.n_walls, self.n_lane_lost, self.n_lane_zone = n_walls, n_lane_lost, n_lane_zone
        self._counts = dict.fromkeys((OBSTACLE, CLEAR, LANE_SEEN, WALLS, LANE_LOST), 0)
        self._walls_armed = True    # LANE → WALL 양쪽 벽 규칙을 세도 되는가
        self.lane_by_zone = False   # 마지막 관측에서 출구를 알았는가 (manager 의 blending 이 본다)

    @property
    def lane_count(self):
        """차선 근거가 연속 몇 번 찼나. manager 의 출구 blending 이 가중치로 쓴다."""
        return self._counts[LANE_SEEN]

    @property
    def lane_needed(self):
        """WALL → LANE 에 필요한 차선 근거 수. 출구를 알면 n_lane_zone, 모르면 n_lane."""
        return self.n_lane_zone if self.lane_by_zone else self.n_lane

    def _update(self, o):
        self.lane_by_zone = o.exit_zone is not None
        both_walls = o.left_wall and o.right_wall
        if not both_walls:
            self._walls_armed = True
        if self.lane_by_zone:
            lane = o.lane_valid and o.exit_zone
        else:
            lane = o.lane_valid and not o.left_wall and not o.right_wall
        conditions = {
            OBSTACLE: o.obstacle_ahead if o.obstacle_new is None else o.obstacle_new,
            # 옆의 박스가 벽 거리를 왜곡하므로, 완전히 지나간 뒤에야 WALL로 돌아간다.
            CLEAR: not o.obstacle_ahead and not o.obstacle_alongside,
            LANE_SEEN: lane,
            WALLS: both_walls and self._walls_armed,
            # 테이프가 끝나 차선을 잃었는데 덕트는 아직 옆에 안 보이는 입구 (2026-12-02 시뮬).
            # lane_follow 는 lost_hold_s 뒤 명령을 끊으므로 그 전에 WALL 로 넘긴다. WALL 은 벽이 없으면
            # 곧고 느리게(lost_speed) 가다가 덕트가 보이면 따라간다.
            # 앞쪽 좌우에 덕트가 보일 때만 넘긴다. 열린 곳에서 차선을 잃고 WALL 로 가면 트랙 밖으로 곧게
            # 나갔다 (RECOVER 가 머리를 바깥으로 돌린 뒤). 그때는 LANE 에 남아 lane_follow 가 끊기면 선다.
            LANE_LOST: not o.lane_valid and o.walls_ahead,
        }
        for name, ok in conditions.items():
            self._counts[name] = self._counts[name] + 1 if ok else 0

    def _lane_ready(self):
        return self._counts[LANE_SEEN] >= self.lane_needed

    def _next(self):
        c = self._counts
        if self.mode == Mode.WALL:
            if c[OBSTACLE] >= self.n_obstacle:
                return Mode.GAP
            if self._lane_ready():
                return Mode.LANE
        elif self.mode == Mode.GAP:
            if c[CLEAR] >= self.n_clear:
                return Mode.LANE if self._lane_ready() else Mode.WALL   # WALL 을 거쳐 같은 스캔에 LANE
        elif self.mode == Mode.LANE:
            if c[WALLS] >= self.n_walls or c[LANE_LOST] >= self.n_lane_lost:
                return Mode.WALL
        return self.mode

    def step(self, obs):
        """관측 하나를 반영하고 현재 모드를 돌려준다."""
        self._update(obs)
        target = self._next()
        if target != self.mode:
            if target == Mode.LANE:
                self._walls_armed = not (obs.left_wall and obs.right_wall)
            lane = 0 if self.mode == Mode.LANE else self._counts[LANE_SEEN]
            self._counts = dict.fromkeys(self._counts, 0)
            self._counts[LANE_SEEN] = lane
            self.mode = target
        return self.mode
