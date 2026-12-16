"""mode_manager의 판단 로직 전체. 노드는 메시지를 옮겨 주기만 한다. rclpy import 금지.

원칙: 판단할 수 없으면 멈춘다. 스캔이 끊기거나, 선택된 제어기의 명령이 끊기거나,
판단 코드에서 예외가 나면(아직 stub인 함수 포함) 전부 속도 0을 낸다.
예외는 하나다: AEB로 선 채 앞이 계속 막혀 있으면 짧게 후진한다 (RECOVER, core/recover.py).
"""
from dataclasses import dataclass, replace

import numpy as np

from mode_manager.core.aeb import (AebLatch, arc_free, front_distance, nearest_clear_steer,
                                   path_ttc, valid_ratio)
from mode_manager.core.fsm import Mode, ModeFSM
from mode_manager.core.observe import observe
from mode_manager.core.recover import Recovery, free_side, rear_blocked

AUTO = 'AUTO'


@dataclass(frozen=True)
class ManagerParams:
    """mode_manager 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    force_mode: str              # AUTO 또는 LANE/WALL/GAP. 고정하면 전환 없이 AEB만 동작
    initial_mode: str            # AUTO일 때 시작 모드
    odom_topic: str              # 실차 /odom, 시뮬레이터 /ego_racecar/odom

    # 전환에 필요한 연속 프레임 수
    n_obstacle: int              # WALL → GAP
    n_clear: int                 # GAP → WALL
    n_lane: int                  # WALL → LANE
    n_walls: int                 # LANE → WALL (양쪽 벽)
    n_lane_lost: int             # LANE → WALL (차선을 잃음). lane_follow 의 lost_hold_s 보다 짧게
    n_lane_zone: int             # WALL → LANE, 코스 기억이 아는 덕트 출구 구간에서 (차선만 보면 된다)

    # 덕트 출구 (/course_remaining, planner:=dwa 의 코스 기억). 끊기거나 NaN 이면 출구를 모른다 → n_lane 규칙
    lane_exit_m: float           # m, 덕트 끝까지 남은 거리가 이 이하면 출구 구간
    course_timeout_s: float      # s
    # 출구 구간에서 WALL 로 가는 동안 차선 근거만큼 LANE 명령을 섞는다 (fsm.lane_count / lane_needed).
    # 두 조향이 blend_agree_deg 보다 다르면 섞지 않는다 (평균이 둘 다 틀린 답이 된다)
    blend_enable: bool
    blend_agree_deg: float

    # 장애물 판정
    break_dist: float            # m
    break_ratio: float           # m/m
    corridor_width: float        # m
    d_obs: float                 # m
    max_obstacle_len: float      # m
    obstacle_min_x: float        # m, 장애물로 새로 볼 때 통로 안 가장 가까운 점이 이만큼은 앞에 있어야 한다
    alongside_x_behind: float    # m, 음수. 차 뒤쪽 어디까지 볼지
    alongside_x_ahead: float     # m
    alongside_half_width: float  # m

    # 벽 판정
    wall_window_deg: float
    wall_max_dist: float         # m
    wall_min_ratio: float        # 0~1

    # 덕트 입구 판정 (LANE → WALL, 차선을 잃었을 때). observe.walls_ahead
    ahead_min_deg: float
    ahead_max_deg: float
    ahead_max_dist: float        # m

    # AEB
    ttc_fov_deg: float           # 정면이 비었는지(front_empty) 보는 시야
    ttc_margin: float            # m, LiDAR → 차 앞끝
    ttc_half_width: float        # m, TTC 를 볼 길의 반폭 (차 반폭 + 여유)
    wheelbase: float             # m, 조향각 → 곡률. wall_follow 의 wheelbase 와 같다
    lidar_x: float               # m, 후륜축 → LiDAR. planner 의 lidar_x 와 같다
    ttc_engage_s: float          # s
    n_aeb_engage: int
    aeb_hold_s: float            # s
    aeb_clear_dist: float        # m
    aeb_clear_half_width: float  # m
    n_aeb_release: int
    min_valid_ratio: float       # 유효 빔이 이 비율 미만이면 LiDAR 이상(blind) 또는 정면이 빔(front_empty)
    blind_fov_deg: float         # LiDAR blind 판정 시야. 이 안 전체가 비면 고장으로 보고 멈춘다
    front_empty_speed: float     # m/s, 정면(ttc_fov_deg)만 비었을 때의 속도 상한. 트인 곳이거나 검은 물체일 수 있다

    # RECOVER: AEB 가 안 풀리면 짧게 후진한다 (docs/interfaces.md)
    recover_enable: bool         # VESC 후진을 실차에서 확인하기 전까지 safe.yaml 은 false
    recover_after_s: float       # s, AEB 가 이만큼 안 풀리면 후진한다
    recover_speed: float         # m/s, 후진 속도의 크기
    recover_dist: float          # m, 한 번에 후진할 거리
    recover_max_s: float         # s, 한 번의 후진 시간 상한 (odom 이 없거나 바퀴가 헛돌 때)
    recover_max_tries: int       # AEB 한 번에 후진할 최대 횟수
    recover_reset_s: float       # s, AEB 가 이만큼 풀려 있으면 시도 횟수를 지운다
    recover_side_deg: float      # 빈 쪽을 볼 앞쪽 좌우 범위 (도)
    recover_rear_x: float        # m, LiDAR 에서 뒤로 이만큼 안에 점이 있으면 후진하지 않는다
    recover_rear_half_width: float  # m

    # 출력. 선택된 제어기의 명령이 오면 바로 낸다. 타이머는 끊김 감시용이다.
    watchdog_rate_hz: float      # 감시 타이머 주기
    republish_after_s: float     # 마지막 발행 뒤 이만큼 지나면 타이머가 다시 낸다 (mux 타임아웃보다 짧게)
    scan_timeout_s: float
    command_timeout_s: float
    lane_timeout_s: float
    odom_timeout_s: float
    max_speed: float             # m/s, 어떤 제어기든 이 값을 넘지 못한다
    lane_max_speed: float        # m/s, /mode 가 LANE 일 때의 상한. WALL 에서 넘어오면 램프 없이 바로 이 값으로 줄인다
    lane_max_lat_accel: float
    min_speed: float             # m/s, 0이 아닌 명령의 하한. 모터가 이보다 느리게는 고르게 못 돈다
    max_accel: float             # m/s², 속도 명령이 올라가는 빠르기의 상한 (모터 a_max 근거)
    max_decel: float             # m/s², 속도 명령이 내려가는 빠르기의 상한. 정지는 제한 없이 바로 0
    max_steer_deg: float
    transition_s: float          # 모드 전환 후 조향 변화율을 제한할 시간
    max_steer_rate_deg: float    # deg/s
    # 속도 상한 = 지금 조향으로 갈 길의 빈 거리 / ttc_cap_s. 박스·코너 앞에서 AEB(ttc_engage_s) 전에 미리 줄인다.
    # ttc_engage_s 보다 크게 둔다. 0 이면 끈다
    ttc_cap_s: float             # s
    # 속도 명령이 실제 속도(odom)보다 이만큼만 앞서게 한다. 0 이면 끈다.
    # 1726 bag: RB 를 누르기 전(차는 서 있음)에도 명령이 5 m/s 까지 올라가 있다가 누르는 순간 계단으로 들어갔고,
    # 줄일 때도 명령 5.0 에서부터 내려와 실제 2.5 m/s 밑으로 내려가기까지 0.4 s 를 헛썼다.
    speed_lead: float            # m/s
    # 조향 안전 필터. 요청 조향의 원호가 (지금 속도 × steer_guard_s) 만큼 비어 있지 않으면
    # 가장 가까운 빈 조향으로 바꾼다 (core/aeb.py nearest_clear_steer). 0 이면 끈다.
    # ttc_engage_s 보다 조금 크게 두어 AEB 가 걸리기 전에 비켜 간다.
    steer_guard_s: float         # s
    steer_guard_step_deg: float  # 후보 조향 간격


@dataclass(frozen=True)
class Output:
    steer: float        # rad
    speed: float        # m/s
    mode: Mode          # /mode 로 내보낼 값. 멈출 때는 STOP
    reason: str = ''    # 멈춘 이유. 주행 중에는 빈 문자열


class ModeManager:
    """제어기 명령 중 하나를 고르고, 위험하면 멈춘다."""

    def __init__(self, p):
        self.p = p
        self.forced = p.force_mode != AUTO
        initial = Mode(p.force_mode if self.forced else p.initial_mode)
        self.fsm = ModeFSM(initial, p.n_obstacle, p.n_clear, p.n_lane, p.n_walls, p.n_lane_lost,
                           p.n_lane_zone)
        self.aeb = AebLatch(
            p.ttc_engage_s, p.n_aeb_engage, p.aeb_hold_s, p.aeb_clear_dist, p.n_aeb_release)
        self.recover = Recovery(
            p.recover_after_s, p.recover_speed, p.recover_dist, p.recover_max_s,
            p.recover_max_tries, p.recover_reset_s)
        self.fault = None
        self.blind = False
        self.front_empty = False
        self._commands = {}
        self._lane_valid = False
        self._lane_t = -np.inf
        self._odom_speed = 0.0
        self._odom_t = -np.inf
        self._course_remaining = np.nan
        self._course_t = -np.inf
        # 덕트 입구(LANE → WALL) 뒤 코스 기억이 다시 시작되기 전에는 지난 바퀴의 0 이하 값이 남아 있다.
        # lane_exit_m 보다 큰 값을 한 번 봐야 출구 판정에 쓴다 (docs/interfaces.md /course_remaining)
        self._course_armed = False
        self._scan_t = -np.inf
        self._scan = None
        self._transition_t = -np.inf
        self._last_output_t = None
        self._last_steer = 0.0
        self._last_speed = 0.0
        self._recover_cause = 'aeb'   # RECOVER 이유: 'aeb' 또는 'stuck' (_stuck)

    def on_command(self, source, steer, speed, now):
        """제어기(Mode.WALL, GAP, LANE)의 명령을 저장한다.

        Returns:
            bool: 지금 선택된 제어기의 명령이면 True. 노드는 이때 바로 output() 을 발행한다.
            타이머를 기다리지 않으므로 평균 반 주기(50 Hz면 10 ms)의 지연이 없어진다.
        """
        self._commands[source] = (steer, speed, now)
        return source == self.fsm.mode

    def republish_due(self, now):
        """감시 타이머용. 마지막 발행 뒤 republish_after_s 가 지났으면 True.

        제어기 명령이 끊겨도 STOP 이 계속 나가야 ackermann_mux 가 /drive 를 살아 있는 입력으로 본다.
        """
        return self._last_output_t is None or now - self._last_output_t >= self.p.republish_after_s

    def on_lane(self, valid, now):
        self._lane_valid = valid
        self._lane_t = now

    def on_odom(self, speed, now):
        self._odom_speed = speed
        self._odom_t = now

    def on_course(self, remaining, now):
        """/course_remaining: 덕트 끝까지 남은 거리 (m). NaN 이면 코스 기억이 모른다."""
        self._course_remaining = remaining
        self._course_t = now
        if np.isfinite(remaining) and remaining > self.p.lane_exit_m:
            self._course_armed = True

    def exit_zone(self, now):
        """덕트 출구 구간인가. 코스 기억이 없거나 끊겼거나 모르면 None (FSM 이 보험 규칙을 쓴다)."""
        if now - self._course_t > self.p.course_timeout_s or not np.isfinite(self._course_remaining):
            return None
        return self._course_armed and self._course_remaining <= self.p.lane_exit_m

    def on_scan(self, ranges, angles, now):
        """스캔 하나로 AEB와 모드를 갱신한다."""
        self._scan_t = now
        self._scan = (ranges, angles)
        p = self.p
        # 12/8 1208_2235: 덕트 출구에서 정면 60° 는 0 % 인데 옆 벽은 보여 전체는 51 % 였다. 정면만 보면
        # 멀쩡한 라이다를 고장으로 보고 서서 움직이지 못했다. 고장은 전체 시야로, 정면은 속도 상한으로 본다.
        self.blind = valid_ratio(ranges, angles, p.blind_fov_deg) < p.min_valid_ratio
        self.front_empty = valid_ratio(ranges, angles, p.ttc_fov_deg) < p.min_valid_ratio

        was_active = self.aeb.active
        curvature = np.tan(self._last_steer) / p.wheelbase  # 지금 바퀴 각도로 갈 길
        ttc = path_ttc(ranges, angles, self._current_speed(now), curvature,
                       p.ttc_half_width, p.lidar_x, p.ttc_margin)
        front = front_distance(ranges, angles, p.aeb_clear_half_width)
        if self.aeb.active:
            # 정면만 보면 직각 코너처럼 "꺾으면 비어 있는" 곳에서 풀리지 않는다. 제어기가 원하는 쪽에서
            # 가장 가까운 빈 원호도 본다. 풀린 뒤에는 output() 의 조향 필터가 그 원호 쪽으로 꺾는다.
            front = max(front, self._release_free(ranges, angles))
        aeb_active = self.aeb.update(ttc, front, now)
        if self.recover.active:
            self._step_recovery(ranges, angles, now)
            return  # 후진하는 동안에는 모드를 바꾸지 않는다
        stuck = not aeb_active and self._stuck(ranges, angles, now)
        if aeb_active or stuck:
            if p.recover_enable and not self.blind:
                self._recover_cause = 'aeb' if aeb_active else 'stuck'
                self.recover.on_aeb(
                    now, not self._rear_blocked(ranges, angles),
                    free_side(ranges, angles, p.recover_side_deg), np.radians(p.max_steer_deg))
            if aeb_active:
                return  # 멈춰 있는 동안에는 모드를 바꾸지 않는다. 해제되면 이전 모드로 돌아간다.
        else:
            self.recover.on_released(now)
        if was_active:
            self._transition_t = now

        if self.forced:
            return
        lane_valid = self._lane_valid and now - self._lane_t <= p.lane_timeout_s
        try:
            obs = replace(observe(ranges, angles, lane_valid, p), exit_zone=self.exit_zone(now))
        except Exception as error:  # stub이나 버그. 차를 세우고 이유를 남긴다.
            self.fault = f'{type(error).__name__}: {error}'
            return
        self.fault = None
        previous = self.fsm.mode
        if self.fsm.step(obs) != previous:
            self._transition_t = now
            if previous == Mode.LANE:
                self._course_armed = False  # 덕트 입구. 코스 기억이 다시 시작될 때까지 지난 값을 믿지 않는다

    def _stuck(self, ranges, angles, now):
        """AEB 는 아니지만 갇혔다: 선택된 제어기가 서라고 하고(속도 0 이하) 정면이 aeb_clear_dist 안에서 막혀 있다.
        서 있으니 TTC 가 무한대라 AEB 로는 잡히지 않는다.

        1210_1739 26~42 s: 코너에서 DWA 가 벽에 붙어(정면 0.13 m) valid=false → wall_follow 가 0 m/s 로 15 초 섰다.
        이 필터는 −22.5° 원호가 비었다고 봤지만 DWA(조향 21°, 차체 원 모델)는 길이 없다고 했다. 옆 원호가 비었는지는 묻지
        않는다: 제어기가 못 가겠다고 하면 조금 물러나 제어기가 다시 고르게 한다.
        """
        command = self._commands.get(self.fsm.mode)
        if command is None or now - command[2] > self.p.command_timeout_s or command[1] > 0.0:
            return False
        return front_distance(ranges, angles, self.p.aeb_clear_half_width) < self.p.aeb_clear_dist

    def _rear_blocked(self, ranges, angles):
        return rear_blocked(ranges, angles, self.p.recover_rear_x, self.p.recover_rear_half_width)

    def _step_recovery(self, ranges, angles, now):
        odom_fresh = now - self._odom_t <= self.p.odom_timeout_s
        can_reverse = not self.blind and not self._rear_blocked(ranges, angles)
        self.recover.on_reversing(now, self._odom_speed if odom_fresh else None, can_reverse)
        if not self.recover.active:
            self._transition_t = now  # 후진 조향에서 제어기 조향으로 천천히 옮긴다

    def output(self, now):
        """지금 내보낼 명령을 계산한다. 명령이 도착했을 때와 감시 타이머에서 부른다."""
        dt = 0.0 if self._last_output_t is None else now - self._last_output_t
        self._last_output_t = now

        hard = self._hard_stop_reason(now)
        if not hard and self.recover.active:
            # 후진은 제어기 명령과 상관없이 낸다. 속도 제한(limit_speed)은 전진용이라 거치지 않는다.
            self._last_speed = 0.0
            self._last_steer = self.recover.steer
            reason = f'{self._recover_cause}, try {self.recover.tries}/{self.recover.max_tries}'
            return Output(self.recover.steer, -self.recover.speed, Mode.RECOVER, reason)

        reason = hard or self._stop_reason(now)
        if reason:
            self._last_speed = 0.0
            return Output(self._last_steer, 0.0, Mode.STOP, reason)

        steer, speed, _ = self._commands[self.fsm.mode]
        steer, speed = self._blend_exit(steer, speed, now)
        max_steer = np.radians(self.p.max_steer_deg)
        steer = float(np.clip(steer, -max_steer, max_steer))
        if now - self._transition_t < self.p.transition_s:
            steer = limit_rate(
                self._last_steer, steer, np.radians(self.p.max_steer_rate_deg), dt)
        steer = self._guard_steer(steer, now)
        self._last_steer = steer
        speed = min(speed, self._speed_cap(steer))
        if self.front_empty:
            speed = min(speed, self.p.front_empty_speed)
        top = self.p.max_speed
        if self.fsm.mode == Mode.LANE:
            top = min(top, self.p.lane_max_speed)
            speed = min(speed, lane_curve_speed_cap(
                steer, self.p.wheelbase, self.p.lane_max_lat_accel))
        self._last_speed = min(limit_speed(
            self._ramp_start(now), float(np.clip(speed, 0.0, top)),
            self.p.min_speed, self.p.max_accel, self.p.max_decel, dt), top)
        return Output(steer, self._last_speed, self.fsm.mode)

    def _hard_stop_reason(self, now):
        """후진 중에도 멈춰야 하는 이유. LiDAR 를 못 믿으면 뒤를 볼 수 없다."""
        if now - self._scan_t > self.p.scan_timeout_s:
            return 'no scan'  # 스캔이 없으면 AEB도 눈이 멀었다.
        if self.blind:
            return 'lidar blind'
        return ''

    def _stop_reason(self, now):
        if self.aeb.active:
            if self.p.recover_enable and self.recover.exhausted:
                return f'aeb, recover failed {self.recover.tries}/{self.recover.max_tries}'
            return 'aeb'
        if self.fault:
            return self.fault
        command = self._commands.get(self.fsm.mode)
        if command is None or now - command[2] > self.p.command_timeout_s:
            return f'no command from {self.fsm.mode.value}'
        return ''

    def _blend_exit(self, steer, speed, now):
        """덕트 출구 구간의 WALL 명령에 LANE 명령을 차선 근거만큼 섞는다. 조건이 안 맞으면 그대로."""
        p, fsm = self.p, self.fsm
        lane = self._commands.get(Mode.LANE)
        if (not p.blend_enable or fsm.mode != Mode.WALL or not fsm.lane_by_zone or fsm.lane_count <= 0
                or lane is None or now - lane[2] > p.command_timeout_s):
            return steer, speed
        weight = min(fsm.lane_count / fsm.lane_needed, 1.0)
        return blend_command(steer, speed, lane[0], lane[1], weight, np.radians(p.blend_agree_deg))

    def _speed_cap(self, steer):
        """이 조향으로 갈 길의 빈 거리를 ttc_cap_s 에 가는 속도 (m/s). 꺼져 있으면 inf.

        path_ttc 에 속도 1 을 넣으면 TTC 가 곧 빈 거리(m)다. AEB 와 같은 길 모양(반폭, 여유)을 본다.
        """
        p = self.p
        if p.ttc_cap_s <= 0.0 or self._scan is None:
            return np.inf
        free = arc_free(*self._scan, steer, p.wheelbase, p.ttc_half_width, p.lidar_x, p.ttc_margin)
        return free / p.ttc_cap_s

    def _ramp_start(self, now):
        """속도 변화율 제한의 출발점. 직전 명령이되, 실제 속도 + speed_lead 를 넘지 않는다."""
        p = self.p
        if p.speed_lead <= 0.0 or now - self._odom_t > p.odom_timeout_s:
            return self._last_speed
        return min(self._last_speed, max(self._odom_speed, 0.0) + p.speed_lead)

    def _guard_steer(self, steer, now):
        """요청 조향의 원호가 막혀 있으면 가장 가까운 빈 조향으로 바꾼다 (steer_guard_s)."""
        p = self.p
        if p.steer_guard_s <= 0.0 or self._scan is None:
            return steer
        speed = max(self._current_speed(now), p.min_speed)
        guarded, _ = nearest_clear_steer(
            *self._scan, steer, speed * p.steer_guard_s, np.radians(p.max_steer_deg),
            np.radians(p.steer_guard_step_deg), p.wheelbase, p.ttc_half_width, p.lidar_x, p.ttc_margin)
        return guarded

    def _release_free(self, ranges, angles):
        """AEB 해제용: 제어기 요청 조향에서 가장 가까운 빈 원호의 빈 거리 (m). 요청이 없으면 0."""
        p = self.p
        command = self._commands.get(self.fsm.mode)
        if command is None:
            return 0.0
        max_steer = np.radians(p.max_steer_deg)
        steer = float(np.clip(command[0], -max_steer, max_steer))
        _, free = nearest_clear_steer(
            ranges, angles, steer, p.aeb_clear_dist, max_steer, np.radians(p.steer_guard_step_deg),
            p.wheelbase, p.ttc_half_width, p.lidar_x, p.ttc_margin)
        return free

    def _current_speed(self, now):
        """AEB에 쓸 속도. odom이 끊겼으면 선택된 제어기의 명령 속도로 대신한다."""
        if now - self._odom_t <= self.p.odom_timeout_s:
            return self._odom_speed
        command = self._commands.get(self.fsm.mode)
        return command[1] if command else 0.0


def blend_command(steer, speed, steer_next, speed_next, weight, agree):
    """지금 모드 명령(steer, speed)에서 다음 모드 명령 쪽으로 weight(0~1) 만큼 옮긴다.

    - 조향은 선형으로 섞는다. weight 1 이면 다음 모드 조향과 같아서, 실제로 넘어가는 순간 조향이 튀지 않는다.
    - 두 조향이 agree(rad) 보다 다르면 섞지 않고 지금 명령을 낸다. 박스 왼쪽/오른쪽처럼 둘 다 맞는 답의
      평균은 박스로 간다.
    - 속도는 둘 중 작은 쪽. 2 m/s 로 덕트를 나오는 WALL 을 출구에서 미리 차선 속도로 줄인다.
    """
    if abs(steer_next - steer) > agree:
        return steer, speed
    return steer + weight * (steer_next - steer), min(speed, speed_next)


def limit_rate(previous, target, max_rate, dt):
    """조향각 변화를 초당 max_rate 이내로 제한한다."""
    max_delta = max_rate * dt
    return float(np.clip(target, previous - max_delta, previous + max_delta))

def lane_curve_speed_cap(steer, wheelbase, max_lat_accel):
    """Kinematic lateral acceleration cap for LANE."""
    if max_lat_accel <= 0.0:
        return np.inf

    curvature = abs(np.tan(steer)) / wheelbase

    if curvature < 1e-9:
        return np.inf

    return float(np.sqrt(max_lat_accel / curvature))

def limit_speed(previous, target, min_speed, max_accel, max_decel, dt):
    """속도 명령을 모터가 따라올 수 있는 변화율 안으로 제한한다.

    - target 이 0 이하면 "멈춰라"이다. 제한 없이 바로 0을 낸다.
    - 0보다 큰 명령은 min_speed 이상으로 올린다. 출발할 때도 min_speed 에서 시작한다.
    - 그 밖에는 직전 명령에서 max_accel·dt 만큼만 올리고 max_decel·dt 만큼만 내린다.
    """
    if target <= 0.0:
        return 0.0
    target = max(target, min_speed)
    # 제한이 inf(제한 없음)이면 dt 가 0이어도 바로 따라간다. inf × 0 은 nan 이라 따로 다룬다.
    up = max_accel * dt if np.isfinite(max_accel) else np.inf
    down = max_decel * dt if np.isfinite(max_decel) else np.inf
    return max(float(np.clip(target, previous - down, previous + up)), min_speed)
