"""경로 추종(track)과 그 부품 테스트. PID 는 라이다, speed_from_* 는 하드웨어·컨트롤 담당이다.

구현하면 xfail이 pass나 fail로 바뀐다. 계획과 이어 붙인 Lab 3·4 상황 테스트는
src/local_planner/test/test_gap.py, test_wall.py 의 TestFollowGap, TestFollowWalls 에 있다.
"""
import numpy as np
import pytest

from control.core.tracking import (
    PID, TrackParams, pure_pursuit_steer, speed_from_front, speed_from_steer, track)

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

WHEELBASE = 0.323
BASE = TrackParams(
    steer_mode='pursuit', max_steer_deg=20.0, wheelbase=WHEELBASE, lookahead_max=1.3,
    kp=1.0, ki=0.0, kd=0.0, i_limit=0.2, min_speed=0.4, max_speed=1.0, slow_dist=0.8, fast_dist=2.5,
    steer_breaks_deg=[10.0, 20.0], speeds=[1.0, 0.7, 0.4], lost_speed=0.0)


def params(**changes):
    return TrackParams(**{**BASE.__dict__, **changes})


def point(d, deg):
    """후륜축에서 거리 d, 각도 deg 인 목표점 배열."""
    a = np.radians(deg)
    return np.array([d * np.cos(a)]), np.array([d * np.sin(a)])


class TestPID:

    def test_proportional(self):
        assert PID(2.0, 0.0, 0.0, 1.0).step(0.5, 0.05) == pytest.approx(1.0)

    def test_integral_accumulates(self):
        pid = PID(0.0, 1.0, 0.0, 10.0)
        pid.step(1.0, 0.1)
        assert pid.step(1.0, 0.1) == pytest.approx(0.2)

    def test_integral_is_limited(self):
        pid = PID(0.0, 1.0, 0.0, 0.15)
        for _ in range(10):
            output = pid.step(1.0, 0.1)
        assert output == pytest.approx(0.15)

    def test_derivative(self):
        pid = PID(0.0, 0.0, 1.0, 1.0)
        pid.step(0.0, 0.1)
        assert pid.step(0.5, 0.1) == pytest.approx(5.0)

    def test_zero_dt_does_not_blow_up(self):
        pid = PID(1.0, 1.0, 1.0, 1.0)
        assert pid.step(0.5, 0.0) == pytest.approx(0.5)


class TestSpeedFromFront:

    @pytest.mark.parametrize('front, expected', [
        (0.0, 0.4), (0.8, 0.4), (1.65, 0.7), (2.5, 1.0), (10.0, 1.0)])
    def test_interpolates(self, front, expected):
        assert speed_from_front(front, 0.4, 1.0, 0.8, 2.5) == pytest.approx(expected)

    def test_nothing_ahead_is_full_speed(self):
        assert speed_from_front(np.inf, 0.4, 1.0, 0.8, 2.5) == pytest.approx(1.0)


class TestSpeedFromSteer:
    TABLE = (np.radians([10.0, 20.0]), [1.0, 0.7, 0.4])

    @pytest.mark.parametrize('degrees, expected', [
        (0.0, 1.0), (9.9, 1.0), (10.0, 0.7), (19.9, 0.7), (20.0, 0.4), (45.0, 0.4)])
    def test_tiers(self, degrees, expected):
        assert speed_from_steer(np.radians(degrees), self.TABLE) == pytest.approx(expected)

    def test_left_and_right_are_the_same(self):
        steer = np.radians(15.0)
        assert speed_from_steer(-steer, self.TABLE) == speed_from_steer(steer, self.TABLE)


class TestPurePursuitSteer:

    def test_arc_through_the_target(self):
        # 후륜축에서 (1, 0.2) 를 지나는 원호: κ = 2·0.2 / (1 + 0.04)
        expected = np.arctan(WHEELBASE * 0.4 / 1.04)
        assert pure_pursuit_steer(1.0, 0.2, WHEELBASE, 5.0) == pytest.approx(expected)

    def test_left_target_steers_left(self):
        assert pure_pursuit_steer(1.0, 0.3, WHEELBASE, 5.0) > 0.0
        assert pure_pursuit_steer(1.0, -0.3, WHEELBASE, 5.0) < 0.0

    def test_far_target_is_pulled_in_along_the_same_direction(self):
        far = pure_pursuit_steer(4.0, 1.0, WHEELBASE, 1.0)
        near = pure_pursuit_steer(4.0 / np.hypot(4.0, 1.0), 1.0 / np.hypot(4.0, 1.0), WHEELBASE, 5.0)
        assert far == pytest.approx(near)

    def test_closer_target_steers_harder(self):
        assert pure_pursuit_steer(0.8, 0.2, WHEELBASE, 5.0) > pure_pursuit_steer(1.6, 0.4, WHEELBASE, 5.0)


class TestTrack:

    def test_pursuit_mode_matches_pure_pursuit_steer(self):
        xs, ys = point(1.0, 7.0)
        steer, _ = track(True, xs, ys, 3.0, None, 0.0, BASE)
        assert steer == pytest.approx(pure_pursuit_steer(xs[0], ys[0], WHEELBASE, 1.3))

    def test_uses_the_last_point(self):
        steer, _ = track(True, [0.5, 1.0], [-0.3, 0.1], 3.0, None, 0.0, BASE)
        assert steer == pytest.approx(pure_pursuit_steer(1.0, 0.1, WHEELBASE, 1.3))

    def test_pid_mode_uses_the_lateral_offset(self):
        pid = PID(1.0, 0.0, 0.0, 1.0)
        steer, _ = track(True, [0.77], [0.1], 3.0, pid, 0.05, params(steer_mode='pid'))
        assert steer == pytest.approx(0.1)

    @pytest.mark.parametrize('y, sign', [(0.5, 1.0), (-0.5, -1.0)])
    def test_target_beside_the_axle_is_full_lock(self, y, sign):
        pid = PID(1.0, 0.0, 0.0, 1.0)
        steer, speed = track(True, [0.0], [y], 1.5, pid, 0.05, params(steer_mode='pid'))
        assert steer == pytest.approx(sign * np.radians(20.0))
        assert pid._prev_error is None  # 코너에서는 PID 상태를 건드리지 않는다

    def test_steering_is_limited(self):
        steer, _ = track(True, *point(0.6, 60.0), 3.0, None, 0.0, BASE)
        assert steer == pytest.approx(np.radians(20.0))

    def test_speed_is_the_slower_of_the_two_rules(self):
        straight = (np.array([1.0]), np.array([0.0]))
        # clearance 1.65 m → 0.7, 직진 → 1.0
        assert track(True, *straight, 1.65, None, 0.0, BASE)[1] == pytest.approx(0.7)
        # clearance 충분 → 1.0, 크게 꺾음(한계 20°) → 0.4
        assert track(True, *point(0.6, 60.0), 3.0, None, 0.0, BASE)[1] == pytest.approx(0.4)

    def test_invalid_path_uses_lost_speed(self):
        assert track(False, [], [], 3.0, None, 0.0, params(lost_speed=0.4)) == (0.0, 0.4)

    def test_unknown_mode_is_an_error(self):
        with pytest.raises(ValueError):
            track(True, [1.0], [0.0], 3.0, None, 0.0, params(steer_mode='typo'))
