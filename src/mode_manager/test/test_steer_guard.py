"""조향 안전 필터(steer_guard_s), 원호로 AEB 해제, 실제 속도 기준 속도 램프(speed_lead).

실차 스캔 (data/samples/, 2026-12-03 bag):
- 1203_1726/scan_duct_fast.npy: 폭 1 m 덕트 직선. 2.5 m/s 로 가다가 DWA 가 +13° 를 내서 AEB (5.98 s)
- 1203_1727/scan_corner_inside.npy: 왼쪽 코너 안쪽 덕트에 0.3 m 로 붙은 채 +25° → 안쪽 모서리에 AEB 5번 반복
- 1203_1727/scan_corner_deadend.npy: 오른쪽 직각 코너 정면 벽 0.45 m. 어느 조향도 0.3 m 안에서 막힌다
"""
import pathlib

import numpy as np
import pytest

from mode_manager.core.aeb import arc_free, nearest_clear_steer
from mode_manager.core.fsm import Mode
from mode_manager.core.manager import ModeManager
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, box, corridor, raycast

SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'
NO_RAMP = {'min_speed': 0.0, 'max_accel': np.inf, 'max_decel': np.inf}


def load(name):
    ranges, angles = np.load(SAMPLES / name).T
    return ranges, angles


DUCT = load('1203_1726/scan_duct_fast.npy')
CORNER = load('1203_1727/scan_corner_inside.npy')
DEADEND = load('1203_1727/scan_corner_deadend.npy')


def geometry(p):
    return p.wheelbase, p.ttc_half_width, p.lidar_x, p.ttc_margin


def guard(scan, steer_deg, need, p=None):
    p = p or make_params()
    steer, free = nearest_clear_steer(
        *scan, np.radians(steer_deg), need, np.radians(p.max_steer_deg),
        np.radians(p.steer_guard_step_deg), *geometry(p))
    return np.degrees(steer), free


def run(scan, steer_deg, speed, odom, steps=4, **overrides):
    """같은 스캔·명령·odom 을 steps 번 넣고 마지막 출력을 돌려준다."""
    manager = ModeManager(make_params(force_mode='WALL', **{**NO_RAMP, **overrides}))
    out = None
    for k in range(steps):
        t = 0.05 * k
        manager.on_odom(odom, t)
        manager.on_scan(*scan, t)
        manager.on_command(Mode.WALL, np.radians(steer_deg), speed, t)
        out = manager.output(t)
    return out


class TestNearestClearSteer:

    def test_clear_request_is_kept(self):
        steer, free = guard(DUCT, 0.0, 2.0)
        assert steer == 0.0 and free >= 2.0

    def test_duct_at_speed_falls_back_to_almost_straight(self):
        # 2.5 m/s × 0.8 s = 2.0 m. +13° 원호는 0.5 m 에서 덕트에 닿는다
        p = make_params()
        assert arc_free(*DUCT, np.radians(13.0), *geometry(p)) < 1.0
        steer, free = guard(DUCT, 13.0, 2.0)
        assert abs(steer) <= 5.0 and free >= 2.0

    def test_inside_corner_steers_less_not_the_other_way(self):
        # +25° 는 안쪽 모서리에 0.14 m. +10~15° 는 비어 있었다
        steer, free = guard(CORNER, 25.0, 0.6)
        assert 5.0 < steer < 25.0 and free >= 0.6

    def test_nothing_clear_returns_the_request(self):
        steer, free = guard(DEADEND, -12.0, 0.4)
        assert steer == pytest.approx(-12.0) and free < 0.4


class TestManagerSteerGuard:

    def test_duct_at_speed_keeps_driving(self):
        out = run(DUCT, 13.0, 2.5, odom=2.5)
        assert out.mode == Mode.WALL and out.speed > 0.0
        assert abs(np.degrees(out.steer)) <= 5.0

    def test_duct_at_speed_without_guard_hits_aeb(self):
        assert run(DUCT, 13.0, 2.5, odom=2.5, steer_guard_s=0.0).reason == 'aeb'

    def test_inside_corner_keeps_driving(self):
        out = run(CORNER, 25.0, 0.75, odom=0.75)
        assert out.mode == Mode.WALL and 5.0 < np.degrees(out.steer) < 25.0

    def test_inside_corner_without_guard_hits_aeb(self):
        assert run(CORNER, 25.0, 0.75, odom=0.75, steer_guard_s=0.0).reason == 'aeb'

    def test_dead_end_still_stops(self):
        assert run(DEADEND, -12.0, 0.5, odom=0.5).reason == 'aeb'


class TestAebReleaseAlongArc:
    """정면이 aeb_clear_dist 보다 가까워도, 제어기가 원하는 쪽 원호가 비어 있으면 풀린다."""

    ANGLES = beam_angles()
    # 폭 2 m 통로. 정면 0.45 m 에 왼쪽으로 치우친 박스 (y 0.1 ~ 0.7). 오른쪽으로 꺾으면 비어 있다
    SCAN = raycast(ANGLES, np.vstack([corridor(2.0), box(0.6, 0.4, 0.3, 0.6)]))

    def stopped_manager(self, request_deg):
        manager = ModeManager(make_params(force_mode='WALL', **NO_RAMP))
        manager.aeb.active = True                       # 이미 AEB 로 선 상태에서 시작한다
        for t in np.arange(0.0, 2.0, 0.05):
            manager.on_odom(0.0, t)
            manager.on_command(Mode.WALL, np.radians(request_deg), 0.5, t)
            manager.on_scan(self.SCAN, self.ANGLES, t)
        return manager

    def test_front_is_blocked(self):
        p = make_params()
        assert arc_free(self.SCAN, self.ANGLES, 0.0, *geometry(p)) < p.aeb_clear_dist

    def test_releases_when_the_requested_side_is_clear(self):
        manager = self.stopped_manager(-20.0)
        assert not manager.aeb.active
        out = manager.output(2.0)
        assert out.mode == Mode.WALL and np.degrees(out.steer) < -5.0

    def test_dead_end_never_releases(self):
        manager = ModeManager(make_params(force_mode='WALL', **NO_RAMP))
        manager.aeb.active = True
        for t in np.arange(0.0, 3.0, 0.05):
            manager.on_odom(0.0, t)
            manager.on_command(Mode.WALL, np.radians(-12.0), 0.5, t)
            manager.on_scan(*DEADEND, t)
        assert manager.output(3.0).reason == 'aeb'


class TestSpeedLead:
    """speed_lead: 속도 명령이 실제 속도(odom) + speed_lead 를 넘어 앞서가지 않는다."""

    CLEAR = raycast(beam_angles(), corridor(2.0))

    def ramp(self, odom, **overrides):
        p = make_params(force_mode='WALL', max_speed=5.0, max_accel=4.0, max_decel=6.0,
                        steer_guard_s=0.0, **overrides)
        manager = ModeManager(p)
        speeds = []
        for t in np.arange(0.0, 1.5, 0.05):
            manager.on_odom(odom(t), t)
            manager.on_scan(self.CLEAR, beam_angles(), t)
            manager.on_command(Mode.WALL, 0.0, 5.0, t)
            speeds.append(manager.output(t).speed)
        return np.array(speeds)

    def test_command_does_not_run_away_while_the_car_stands(self):
        # 1726: RB 를 누르기 전(odom 0)에도 명령이 5 m/s 까지 올라가 있었다
        speeds = self.ramp(lambda t: 0.0)
        assert speeds.max() <= make_params().speed_lead + 4.0 * 0.05 + 1e-9

    def test_follows_the_car_up(self):
        speeds = self.ramp(lambda t: 2.0 * t)          # 2 m/s² 로 가속하는 차
        assert speeds[-1] == pytest.approx(min(5.0, 2.0 * 1.45 + make_params().speed_lead), abs=0.25)

    def test_off_when_zero(self):
        assert self.ramp(lambda t: 0.0, speed_lead=0.0).max() == pytest.approx(5.0)
