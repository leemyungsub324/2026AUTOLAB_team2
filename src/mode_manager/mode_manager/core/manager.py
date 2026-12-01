"""mode_manager의 판단 로직 전체. 노드는 메시지를 옮겨 주기만 한다. rclpy import 금지.

원칙: 판단할 수 없으면 멈춘다. 스캔이 끊기거나, 선택된 제어기의 명령이 끊기거나,
판단 코드에서 예외가 나면(아직 stub인 함수 포함) 전부 속도 0을 낸다.
예외: 차선 감시(lane_monitor)는 판단할 수 없으면 아무것도 하지 않는다. 감시는 속도 상한만 낮추고 STOP 을 내지 않는다.
"""
from dataclasses import dataclass
from typing import List

import numpy as np

from mode_manager.core.aeb import AebLatch, front_distance, path_ttc, valid_ratio
from mode_manager.core.fsm import Mode, ModeFSM
from mode_manager.core.lane_monitor import MonitorLatch, monitor_deviation
from mode_manager.core.observe import observe

AUTO = 'AUTO'


@dataclass(frozen=True)
class ManagerParams:
    """mode_manager 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    force_mode: str              # AUTO 또는 LANE/WALL/GAP. 고정하면 전환 없이 AEB만 동작
    initial_mode: str            # AUTO일 때 시작 모드
    odom_topic: str              # 실차 /odom, 시뮬레이터 /ego_racecar/odom

    # 전환에 필요한 연속 프레임 수
    use_wall: bool               # false: GAP 하나로 달린다 (WALL 안 씀). true: WALL 기본 + 장애물 때 GAP
    n_obstacle: int              # WALL → GAP
    n_clear: int                 # GAP → WALL
    n_grid_lost: int             # /scan_int 가 끊긴 스캔 수 → LANE (백업)
    n_grid_back: int             # /scan_int 가 돌아온 스캔 수 → WALL

    # 장애물 판정
    break_dist: float            # m
    break_ratio: float           # m/m
    corridor_width: float        # m
    d_obs: float                 # m
    max_obstacle_len: float      # m
    alongside_x_behind: float    # m, 음수. 차 뒤쪽 어디까지 볼지
    alongside_x_ahead: float     # m
    alongside_half_width: float  # m

    # AEB. TTC 는 지금 조향으로 달릴 경로(폭 2×aeb_clear_half_width) 위의 점만 본다.
    ttc_fov_deg: float
    ttc_margin: float            # m, LiDAR 에서 차 앞끝까지
    wheelbase: float             # m, 경로 곡률 계산용. vesc.yaml 과 같은 값
    lidar_x: float               # m, 후륜축에서 LiDAR 까지 (mount.yaml 의 laser x)
    ttc_engage_s: float          # s
    n_aeb_engage: int
    aeb_hold_s: float            # s
    aeb_clear_dist: float        # m
    aeb_clear_half_width: float  # m, AEB 경로 반폭이자 해제 판단 통로 반폭
    n_aeb_release: int
    min_valid_ratio: float       # 유효 빔이 이 비율 미만이면 LiDAR 이상으로 본다
    blind_fill_deg: float        # 좌우 이 각도 안에 유효 빔이 있으면 그 빔도 유효로 센다
    n_blind: int                 # 이상이 이만큼 연속이면 멈춘다

    # 출력. 선택된 제어기의 명령이 오면 바로 낸다. 타이머는 끊김 감시용이다.
    watchdog_rate_hz: float      # 감시 타이머 주기
    republish_after_s: float     # 마지막 발행 뒤 이만큼 지나면 타이머가 다시 낸다 (mux 타임아웃보다 짧게)
    scan_timeout_s: float
    command_timeout_s: float
    grid_timeout_s: float        # /scan_int 가 이보다 오래 안 오면 local_grid 가 죽은 것으로 본다
    odom_timeout_s: float
    max_speed: float             # m/s, 어떤 제어기든 이 값을 넘지 못한다
    min_speed: float             # m/s, 0이 아닌 명령의 하한. 모터가 이보다 느리게는 고르게 못 돈다
    max_accel: float             # m/s², 속도 명령이 올라가는 빠르기의 상한 (모터 a_max 근거)
    max_decel: float             # m/s², 속도 명령이 내려가는 빠르기의 상한. 정지는 제한 없이 바로 0
    max_steer_deg: float         # 왼쪽(+) 조향 한계
    max_steer_right_deg: float   # 오른쪽(−) 조향 한계, 양수로 적는다. 서보 한계(servo_max) 때문에 왼쪽과 다르다
    transition_s: float          # 모드 전환 후 조향 변화율을 제한할 시간
    max_steer_rate_deg: float    # deg/s

    # 차선 감시 (core/lane_monitor.py). 조향은 바꾸지 않고 속도 상한만 낮춘다. STOP 은 내지 않는다.
    monitor_enable: bool         # launch 인자 monitor 로 덮어쓴다
    monitor_xs_m: List[float]    # 통로 중심과 모델 경로를 비교할 x (m, 후륜축 기준)
    monitor_band_m: float        # 각 x 에서 ±이 범위의 점만 본다 (m)
    monitor_min_width_m: float   # 통로 폭이 이 범위 밖이면 그 x 는 비교하지 않는다 (m)
    monitor_max_width_m: float
    monitor_min_valid: int       # 비교한 x 가 이보다 적으면 판단 불가(NaN)
    monitor_dev_m: float         # 편차가 이보다 큰 프레임이 n_monitor_bad 번 이어지면 속도 상한
    monitor_release_m: float     # 상한 중 편차가 이 이하인 프레임이 n_monitor_good 번 이어지면 해제
    n_monitor_bad: int
    n_monitor_good: int
    monitor_max_age_s: float     # 모델 출력이 이보다 오래됐으면 비교하지 않는다 (받은 시각 기준)
    monitor_nan_release_s: float  # 판단 불가가 이만큼 이어지면 상한을 푼다
    monitor_speed_cap: float     # m/s, 상한 중 속도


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
        if not self.forced and not p.use_wall and initial == Mode.WALL:
            initial = Mode.GAP   # GAP 단일 체제. force_mode:=WALL 로 시험할 때는 그대로 둔다
        self.fsm = ModeFSM(initial, p.n_obstacle, p.n_clear, p.n_grid_lost, p.n_grid_back,
                           p.use_wall)
        self.aeb = AebLatch(
            p.ttc_engage_s, p.n_aeb_engage, p.aeb_hold_s, p.aeb_clear_dist, p.n_aeb_release)
        self.fault = None
        self.blind = False
        self._blind_count = 0
        self._commands = {}
        self._grid_t = -np.inf
        self._odom_speed = 0.0
        self._odom_t = -np.inf
        self._scan_t = -np.inf
        self._transition_t = -np.inf
        self._last_output_t = None
        self._last_steer = 0.0
        self._last_speed = 0.0
        # 차선 감시
        self.monitor = MonitorLatch(p.monitor_dev_m, p.monitor_release_m, p.n_monitor_bad,
                                    p.n_monitor_good, p.monitor_nan_release_s)
        self.lane_dev = float('nan')  # 마지막 편차 (m). /lane_dev 로 낸다
        self.monitor_error = None     # 감시 계산에서 난 예외. 주행에는 영향이 없다
        self.laser_xy = None          # TF base_link → laser. 노드가 TF 를 읽으면 넣는다
        self._model = None            # (xs, ys, 받은 시각)
        self._obs = None              # 마지막 Observation. 장애물 회피 중에는 감시를 멈춘다

    @property
    def capped(self):
        """감시자가 속도 상한을 걸었는가."""
        return self.p.monitor_enable and self.monitor.capped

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

    def on_grid(self, now, ranges=None, angles=None):
        """/scan_int 가 도착했다. AEB와 장애물 판단은 실제 LiDAR 로만 하고, 이 내용은 차선 감시에만 쓴다.

        ranges, angles 가 있고 monitor_enable 이면 편차를 한 번 계산한다 (/scan_int 주기, 약 20 Hz).
        """
        self._grid_t = now
        if self.p.monitor_enable and ranges is not None:
            self._update_monitor(ranges, angles, now)

    def on_lane_model(self, xs, ys, now):
        """모델 waypoint (valid 인 것만). now 는 받은 시각이다 (카메라 stamp 는 우리 시계와 어긋난다)."""
        self._model = (xs, ys, now)

    def _update_monitor(self, ranges, angles, now):
        """편차를 구해 래치에 넣는다. 판단할 수 없으면 NaN. 어떤 경우에도 STOP 을 만들지 않는다."""
        p = self.p
        dev = float('nan')
        model = self._model
        fresh = model is not None and now - model[2] <= p.monitor_max_age_s
        if self.laser_xy is not None and fresh:
            try:
                dev = monitor_deviation(ranges, angles, self.laser_xy, model[0], model[1], p)
                self.monitor_error = None
            except Exception as error:  # 감시 버그로 차를 세우지 않는다. 노드가 로그로 남긴다
                self.monitor_error = f'{type(error).__name__}: {error}'
        obs = self._obs
        suppressed = obs is None or obs.obstacle_ahead or obs.obstacle_alongside
        self.lane_dev = dev
        self.monitor.step(dev, suppressed, now)

    def on_odom(self, speed, now):
        self._odom_speed = speed
        self._odom_t = now

    def on_scan(self, ranges, angles, now):
        """스캔 하나로 AEB와 모드를 갱신한다."""
        self._scan_t = now
        p = self.p
        # 덕트 앞에서는 빔이 순간적으로 거의 다 빠질 때가 있다(1201_2018: 597 프레임, 최장 1.6초).
        # 이웃 빔으로 메우고, n_blind 프레임 연속일 때만 눈이 멀었다고 본다.
        looks_blind = valid_ratio(
            ranges, angles, p.ttc_fov_deg, p.blind_fill_deg) < p.min_valid_ratio
        self._blind_count = self._blind_count + 1 if looks_blind else 0
        self.blind = self._blind_count >= p.n_blind

        was_active = self.aeb.active
        ttc = path_ttc(
            ranges, angles, self._current_speed(now), self._last_steer, p.wheelbase,
            p.lidar_x, p.aeb_clear_half_width, p.ttc_margin, p.ttc_fov_deg)
        front = front_distance(ranges, angles, p.aeb_clear_half_width)
        if self.aeb.update(ttc, front, now):
            return  # 멈춰 있는 동안에는 모드를 바꾸지 않는다. 해제되면 이전 모드로 돌아간다.
        if was_active:
            self._transition_t = now

        if self.forced and not p.monitor_enable:
            return
        grid_alive = now - self._grid_t <= p.grid_timeout_s
        try:
            obs = observe(ranges, angles, grid_alive, p)
        except Exception as error:  # stub이나 버그. 차를 세우고 이유를 남긴다.
            self._obs = None
            if not self.forced:     # 고정 모드에서는 감시용으로만 돌린 것이라 차를 세우지 않는다
                self.fault = f'{type(error).__name__}: {error}'
            return
        self._obs = obs
        if self.forced:
            return
        self.fault = None
        previous = self.fsm.mode
        if self.fsm.step(obs) != previous:
            self._transition_t = now

    def output(self, now):
        """지금 내보낼 명령을 계산한다. 명령이 도착했을 때와 감시 타이머에서 부른다."""
        dt = 0.0 if self._last_output_t is None else now - self._last_output_t
        self._last_output_t = now

        reason = self._stop_reason(now)
        if reason:
            self._last_speed = 0.0
            return Output(self._last_steer, 0.0, Mode.STOP, reason)

        steer, speed, _ = self._commands[self.fsm.mode]
        steer = float(np.clip(
            steer, -np.radians(self.p.max_steer_right_deg), np.radians(self.p.max_steer_deg)))
        if now - self._transition_t < self.p.transition_s:
            steer = limit_rate(
                self._last_steer, steer, np.radians(self.p.max_steer_rate_deg), dt)
        self._last_steer = steer
        speed = float(np.clip(speed, 0.0, self.p.max_speed))
        if self.capped:   # 차선 감시: 조향은 그대로, 속도 상한만
            speed = min(speed, self.p.monitor_speed_cap)
        self._last_speed = limit_speed(
            self._last_speed, speed, self.p.min_speed, self.p.max_accel, self.p.max_decel, dt)
        return Output(steer, self._last_speed, self.fsm.mode)

    def _stop_reason(self, now):
        if now - self._scan_t > self.p.scan_timeout_s:
            return 'no scan'  # 스캔이 없으면 AEB도 눈이 멀었다.
        if self.blind:
            return 'lidar blind'
        if self.aeb.active:
            return 'aeb'
        if self.fault:
            return self.fault
        command = self._commands.get(self.fsm.mode)
        if command is None or now - command[2] > self.p.command_timeout_s:
            return f'no command from {self.fsm.mode.value}'
        return ''

    def _current_speed(self, now):
        """AEB에 쓸 속도. odom이 끊겼으면 선택된 제어기의 명령 속도로 대신한다."""
        if now - self._odom_t <= self.p.odom_timeout_s:
            return self._odom_speed
        command = self._commands.get(self.fsm.mode)
        return command[1] if command else 0.0


def limit_rate(previous, target, max_rate, dt):
    """조향각 변화를 초당 max_rate 이내로 제한한다."""
    max_delta = max_rate * dt
    return float(np.clip(target, previous - max_delta, previous + max_delta))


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
