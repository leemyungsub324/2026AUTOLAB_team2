"""차선 추종 조향 계약 테스트. (팀원 C) 구현하면 xfail이 pass나 fail로 바뀐다."""
import numpy as np
import pytest

from control.core.lane_ctrl import LaneCtrlParams, lane_steer

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

PARAMS = LaneCtrlParams(
    k_lateral=1.0, k_heading=0.5, max_steer_deg=20.0, speed=0.8, lost_hold_s=1.0, lost_speed=0.4)


def test_on_center_goes_straight():
    assert lane_steer(0.0, 0.0, PARAMS) == pytest.approx(0.0)


def test_car_left_of_center_steers_right():
    assert lane_steer(0.1, 0.0, PARAMS) < 0.0


def test_car_right_of_center_steers_left():
    assert lane_steer(-0.1, 0.0, PARAMS) > 0.0


def test_car_turned_counter_clockwise_steers_right():
    assert lane_steer(0.0, 0.1, PARAMS) < 0.0


def test_gains_are_applied():
    assert lane_steer(0.1, 0.1, PARAMS) == pytest.approx(-(1.0 * 0.1 + 0.5 * 0.1))


def test_steering_is_limited():
    limit = np.radians(PARAMS.max_steer_deg)
    assert lane_steer(10.0, 0.0, PARAMS) == pytest.approx(-limit)
    assert lane_steer(-10.0, 0.0, PARAMS) == pytest.approx(limit)
