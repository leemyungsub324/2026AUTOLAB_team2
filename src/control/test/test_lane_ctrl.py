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


# ---- 코너 조향 붙잡기 (turn_hold) ----
import pathlib  # noqa: E402

from control.core.lane_ctrl import TurnHoldParams, TurnHoldState, turn_hold  # noqa: E402

HOLD = TurnHoldParams(turn_side='left', turn_min_deg=15.0, turn_confirm_n=2, turn_confirm_s=0.15,
                      turn_release_dps=60.0, turn_hold_s=0.3)
FLIP = pathlib.Path(__file__).parents[3] / 'data' / 'samples' / '1217_1419' / 'lane_corner_flip.npz'


def run_hold(steers_deg, dt=0.04, p=HOLD):
    state, out = TurnHoldState(), []
    for i, s in enumerate(steers_deg):
        steer, state = turn_hold(np.radians(s), i * dt, state, p)
        out.append(np.degrees(steer))
    return np.array(out)


def replay(prefix, p=HOLD):
    """샘플 waypoint → fast.yaml 의 pure_pursuit (lookahead 1.0, 축간 0.323, 25°) → turn_hold. (원래, 붙잡은 뒤) deg"""
    data = np.load(FLIP)
    state, raw, out = TurnHoldState(), [], []
    for t, xs, ys in zip(data[f'{prefix}_t'], data[f'{prefix}_xs'], data[f'{prefix}_ys']):
        steer = pure_pursuit(xs, ys, 1.0, 0.323, np.radians(25.0))
        held, state = turn_hold(steer, t, state, p)
        raw.append(np.degrees(steer))
        out.append(np.degrees(held))
    return np.array(raw), np.array(out)


class TestTurnHold:

    def test_off_passes_everything_through(self):
        off = TurnHoldParams(**{**HOLD.__dict__, 'turn_side': 'none'})
        seq = [0.0, 20.0, 0.0, 22.0, -3.0]
        assert run_hold(seq, p=off) == pytest.approx(seq)

    def test_a_single_corner_frame_is_ignored(self):
        # 직선에서 한 장짜리 왼쪽 잡음은 붙잡지 않는다
        assert run_hold([0.0, 20.0, 0.0, 0.0]) == pytest.approx([0.0, 20.0, 0.0, 0.0])

    def test_alternating_frames_keep_turning(self):
        out = run_hold([19.0, -1.0, 24.0, -4.0, 25.0, 0.0, 0.0, 0.0])
        assert out[3] > 20.0 and out[5] > 20.0   # 틀린 프레임 대신 직전 조향에서 천천히 푼다
        assert out[-1] < out[5]                   # 계속 풀린다

    def test_release_is_rate_limited_then_let_go(self):
        out = run_hold([20.0, 20.0] + [0.0] * 12)  # 마지막 코너 프레임 0.04 s, turn_hold_s 0.3 → 0.34 s(8번)까지 붙잡는다
        assert np.diff(out[1:9]) == pytest.approx(np.full(7, -60.0 * 0.04))
        assert out[9:] == pytest.approx(0.0)       # 그 뒤에는 놓는다

    def test_gradual_exit_is_followed(self):
        seq = [20.0, 20.0, 18.0, 16.0, 14.0, 12.0, 10.0, 8.0, 6.0]   # 프레임당 2° = 50 °/s < 60 °/s
        assert run_hold(seq) == pytest.approx(seq)

    def test_other_side_is_not_held(self):
        assert run_hold([-20.0, -20.0, 0.0]) == pytest.approx([-20.0, -20.0, 0.0])

    def test_right_side_mirrors_left(self):
        right = TurnHoldParams(**{**HOLD.__dict__, 'turn_side': 'right'})
        assert run_hold([-19.0, 1.0, -24.0, 4.0], p=right) == pytest.approx(-run_hold([19.0, -1.0, 24.0, -4.0]))

    def test_unknown_side_is_an_error(self):
        bad = TurnHoldParams(**{**HOLD.__dict__, 'turn_side': 'ccw'})
        with pytest.raises(ValueError):
            turn_hold(0.0, 0.0, TurnHoldState(), bad)

    def test_bag_corner_flip_keeps_turning_left(self):
        # 1217_1419 44.2~45.0 s: 경로가 +19/−1/+24/−4/+25/0° 로 번갈아 나오다 0° 로 굳었다 (사람이 정지)
        raw, out = replay('flip')
        assert raw.mean() < 5.0                   # 원래는 평균 거의 직진
        assert out.mean() > 8.0                   # 붙잡으면 왼쪽으로 계속 꺾는다
        assert np.all(out >= raw - 1e-9)          # 덜 꺾게 바꾸지는 않는다

    def test_bag_smooth_corner_is_almost_unchanged(self):
        # 같은 bag 30~32 s, 같은 코너를 잘 돈 랩. 붙잡기가 거의 끼어들지 않는다
        raw, out = replay('smooth')
        assert np.mean(np.abs(out - raw) > 0.01) < 0.15
        assert np.max(out - raw) < 6.0
