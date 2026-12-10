"""차선 추종 테스트. select_path 는 구현 완료, pure_pursuit 는 카메라 담당 계약 테스트."""
import numpy as np
import pytest

import pathlib

from control.core.lane_ctrl import LaneCtrlParams, flip_hold, pure_pursuit, select_path

PARAMS = LaneCtrlParams(
    wheelbase=0.25, lookahead_m=1.0, max_steer_deg=20.0, speed=0.8, lost_hold_s=1.0,
    lost_speed=0.4, use_model=True, model_timeout_s=0.2, max_model_dev_m=0.15,
    flip_min_deg=10.0, flip_new_deg=2.0, flip_hold_frames=3)
XS = np.array([0.5, 1.0, 1.5, 2.0])
CLASSIC = (XS, np.zeros(4))
MAX_STEER = np.radians(20.0)
SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'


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


class TestFlipHold:
    """12/10 밤: 꺾는 중 반대쪽으로 튄 조향을 flip_hold_frames 프레임까지 거른다."""

    def run(self, seq_deg):
        last, held, out = 0.0, 0, []
        for s in np.radians(seq_deg):
            last, held = flip_hold(s, last, held, PARAMS)
            out.append(np.degrees(last))
        return np.array(out)

    def test_single_flip_while_turning_is_held(self):
        assert self.run([15, 15, -6, 15]) == pytest.approx([15, 15, 15, 15])

    def test_lasting_flip_is_accepted_after_the_hold(self):
        out = self.run([15, -8, -8, -8, -8, -8])
        assert out[1:4] == pytest.approx([15, 15, 15]) and out[4] == pytest.approx(-8)

    def test_straightening_on_the_same_side_is_not_held(self):
        assert self.run([15, 6, 3, 0]) == pytest.approx([15, 6, 3, 0])

    def test_small_angles_are_not_held(self):
        assert self.run([8, -5, 1.5, -1]) == pytest.approx([8, -5, 1.5, -1])

    def test_real_flip_from_1915(self):
        # 1210_1915 10.34 s, CCW 카메라 구간 왼쪽 코너: +12.3° 다음 한 프레임만 −3.0° 로 뒤집혔다
        rec = np.load(SAMPLES / '1210_1915' / 'lane_steer_flip.npz')
        out = self.run(rec['steer_deg'])
        i = int(np.argmin(rec['steer_deg']))
        assert rec['steer_deg'][i] < 0.0 < rec['steer_deg'][i - 1]
        assert out[i] == pytest.approx(rec['steer_deg'][i - 1])          # 거름
        assert np.all(out[i + 1:] > 0.0)
        assert np.sum(np.abs(out - rec['steer_deg']) > 1e-3) == 1        # 그 한 프레임만 바뀐다
