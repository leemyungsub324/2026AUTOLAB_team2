"""차선 추종 테스트. select_path 는 구현 완료, pure_pursuit 는 카메라 담당 계약 테스트."""
import numpy as np
import pytest

from control.core.lane_ctrl import LaneCtrlParams, pure_pursuit, select_path

PARAMS = LaneCtrlParams(
    wheelbase=0.25, lookahead_m=1.0, max_steer_deg=20.0, speed=0.8, lost_hold_s=1.0,
    lost_speed=0.4, use_model=True, model_timeout_s=0.2, max_model_dev_m=0.15)
XS = np.array([0.5, 1.0, 1.5, 2.0])
CLASSIC = (XS, np.zeros(4))
MAX_STEER = np.radians(20.0)


def shifted(dy):
    return XS, np.full(4, dy)


class TestSelectPath:

    def test_no_classic_lane_means_no_path_even_with_a_model(self):
        assert select_path(None, shifted(0.0), PARAMS) is None

    def test_classic_alone_is_used(self):
        xs, ys, source = select_path(CLASSIC, None, PARAMS)
        assert source == 'classic'
        assert np.array_equal(xs, XS) and np.array_equal(ys, np.zeros(4))

    def test_model_is_used_when_it_agrees(self):
        _, ys, source = select_path(CLASSIC, shifted(0.1), PARAMS)
        assert source == 'model'
        assert ys == pytest.approx(0.1)

    def test_model_is_rejected_when_it_disagrees(self):
        _, ys, source = select_path(CLASSIC, shifted(0.3), PARAMS)
        assert source == 'classic'
        assert ys == pytest.approx(0.0)

    def test_one_bad_point_rejects_the_model(self):
        ys = np.array([0.0, 0.0, 0.0, 0.4])
        assert select_path(CLASSIC, (XS, ys), PARAMS)[2] == 'classic'

    def test_model_can_be_switched_off(self):
        off = LaneCtrlParams(**{**PARAMS.__dict__, 'use_model': False})
        assert select_path(CLASSIC, shifted(0.0), off)[2] == 'classic'

    def test_model_with_a_different_number_of_points_is_rejected(self):
        assert select_path(CLASSIC, (XS[:2], np.zeros(2)), PARAMS)[2] == 'classic'

    def test_model_with_nan_is_rejected(self):
        assert select_path(CLASSIC, (XS, np.full(4, np.nan)), PARAMS)[2] == 'classic'


@pytest.mark.xfail(raises=NotImplementedError)
class TestPurePursuit:

    def steer(self, ys, lookahead=1.0):
        return pure_pursuit(XS, np.asarray(ys, dtype=float), lookahead, 0.25, MAX_STEER)

    def test_points_straight_ahead_go_straight(self):
        assert self.steer([0.0, 0.0, 0.0, 0.0]) == pytest.approx(0.0)

    def test_target_on_the_left_steers_left(self):
        assert self.steer([0.05, 0.1, 0.15, 0.2]) > 0.0

    def test_target_on_the_right_steers_right(self):
        assert self.steer([-0.05, -0.1, -0.15, -0.2]) < 0.0

    def test_formula(self):
        # 목표점 (1.0, 0.1): L² = 1.01, κ = 0.2 / 1.01, δ = atan(0.25 κ)
        expected = np.arctan(0.25 * 2.0 * 0.1 / 1.01)
        assert self.steer([0.05, 0.1, 0.15, 0.2]) == pytest.approx(expected, abs=1e-3)

    def test_lookahead_picks_the_target_point(self):
        # 가까운 점만 왼쪽에 있다. lookahead 가 멀면 그 점을 보지 않는다.
        ys = [0.2, 0.0, 0.0, 0.0]
        assert self.steer(ys, lookahead=0.5) > 0.0
        assert self.steer(ys, lookahead=2.0) == pytest.approx(0.0)

    def test_steering_is_limited(self):
        assert self.steer([0.5, 1.0, 1.5, 2.0], lookahead=0.5) == pytest.approx(MAX_STEER)
        assert self.steer([-0.5, -1.0, -1.5, -2.0], lookahead=0.5) == pytest.approx(-MAX_STEER)
