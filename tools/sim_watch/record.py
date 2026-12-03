"""시뮬레이터 주행을 랩과 멈춤 이벤트로 정리한다. ROS 없이 테스트한다.

scripts/sim_watch.py 가 토픽을 받아 이 파일의 클래스에 넣는다.
좌표는 시뮬레이터 map 프레임 (m, rad).
"""
from dataclasses import dataclass, field
import math
from typing import List, Optional


@dataclass(frozen=True)
class Gate:
    """랩을 세는 출발선. (x, y) 를 지나고 theta 방향에 수직인 길이 2×half_width 의 선분."""

    x: float
    y: float
    theta: float       # 차가 이 방향으로 지나가야 한 바퀴로 센다
    half_width: float  # m. 선분 밖으로 지나가면 세지 않는다 (트랙 반대편이 같은 직선 위에 있을 때)

    def along(self, x, y):
        """출발선 기준 진행 방향 거리. 선 앞(지나간 쪽)이 + 이다."""
        return (x - self.x) * math.cos(self.theta) + (y - self.y) * math.sin(self.theta)

    def lateral(self, x, y):
        """출발선 위에서 중심까지의 옆 거리."""
        return -(x - self.x) * math.sin(self.theta) + (y - self.y) * math.cos(self.theta)

    def crossed(self, prev, cur):
        """prev → cur 로 움직이며 출발선을 정방향으로 넘었는가."""
        a, b = self.along(*prev), self.along(*cur)
        if not (a < 0.0 <= b):
            return False
        s = a / (a - b)  # 선과 만나는 지점의 비율
        x = prev[0] + s * (cur[0] - prev[0])
        y = prev[1] + s * (cur[1] - prev[1])
        return abs(self.lateral(x, y)) <= self.half_width


class LapCounter:
    """출발선을 정방향으로 넘을 때마다 랩 타임을 잰다.

    - reset(t): 차를 출발선에 놓은 순간. 이때부터 첫 랩을 잰다.
    - reset 없이 시작하면 처음 출발선을 넘을 때부터 잰다.
    - 출발선 근처에서 앞뒤로 흔들려 두 번 넘는 것을 막으려고, min_lap_dist 이상 달려야 한 바퀴로 센다.
    """

    def __init__(self, gate, min_lap_dist):
        self.gate = gate
        self.min_lap_dist = min_lap_dist
        self.laps: List[float] = []
        self._prev = None
        self._start_t: Optional[float] = None
        self._dist = 0.0

    def reset(self, t):
        self._prev = None
        self._start_t = t
        self._dist = 0.0

    def update(self, t, x, y):
        """위치 하나를 넣는다. 한 바퀴를 마쳤으면 그 랩 타임(s), 아니면 None."""
        cur = (x, y)
        prev, self._prev = self._prev, cur
        if prev is None:
            return None
        self._dist += math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        if not self.gate.crossed(prev, cur):
            return None
        if self._start_t is None:  # reset 없이 시작: 처음 넘은 순간부터 잰다
            self._start_t, self._dist = t, 0.0
            return None
        if self._dist < self.min_lap_dist:
            return None
        lap = t - self._start_t
        self.laps.append(lap)
        self._start_t, self._dist = t, 0.0
        return lap


class StuckDetector:
    """차가 stuck_s 동안 계속 서 있으면 한 번 알린다. 다시 움직여야 다음 멈춤을 센다."""

    def __init__(self, stuck_s, speed_eps):
        self.stuck_s = stuck_s
        self.speed_eps = speed_eps
        self._since: Optional[float] = None
        self._fired = False

    def reset(self):
        self._since = None
        self._fired = False

    def update(self, t, speed):
        """속도 하나를 넣는다. 이번에 '멈춤'으로 판정했으면 True."""
        if abs(speed) > self.speed_eps:
            self.reset()
            return False
        if self._since is None:
            self._since = t
        if not self._fired and t - self._since >= self.stuck_s:
            self._fired = True
            return True
        return False


@dataclass
class StuckEvent:
    t: float       # 감시 시작부터 s
    x: float
    y: float
    yaw_deg: float
    mode: str      # 멈추기 직전의 주행 모드 (STOP 이 아닌 마지막 값)
    reason: str    # mode_manager 의 마지막 'STOP: ...' 로그


@dataclass
class RunRecord:
    """한 번의 감시 결과."""

    laps: List[float] = field(default_factory=list)
    stucks: List[StuckEvent] = field(default_factory=list)
    mode_time: dict = field(default_factory=dict)  # 모드별 누적 시간 (s)
    max_speed: float = 0.0
    duration: float = 0.0

    def add_mode_time(self, mode, dt):
        self.mode_time[mode] = self.mode_time.get(mode, 0.0) + dt

    def summary(self):
        """사람이 읽는 요약 여러 줄."""
        lines = [f'감시 시간 {self.duration:.1f} s, 최고 속도 {self.max_speed:.2f} m/s']
        if self.laps:
            laps = ', '.join(f'{t:.1f}' for t in self.laps)
            lines.append(f'랩 {len(self.laps)}회: {laps} s (최고 {min(self.laps):.1f} s)')
        else:
            lines.append('랩 0회')
        total = sum(self.mode_time.values()) or 1.0
        modes = ', '.join(f'{m} {100 * t / total:.0f}%' for m, t in sorted(self.mode_time.items()))
        lines.append(f'모드 비율: {modes}')
        lines.append(f'멈춤 {len(self.stucks)}회')
        for e in self.stucks:
            lines.append(f'  t={e.t:6.1f}s  ({e.x:6.2f}, {e.y:6.2f}) {e.yaw_deg:4.0f}°  '
                         f'직전 {e.mode}  {e.reason}')
        return lines
