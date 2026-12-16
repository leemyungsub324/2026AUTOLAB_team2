import numpy as np
import pytest
from mode_manager.core.fsm import Mode
from mode_manager.core.manager import lane_curve_speed_cap
from test_manager import forced, CLEAR_SCAN, ANGLES


@pytest.mark.parametrize('deg', [-25, -20, -15, 15, 20, 25])
def test_curve_limit_formula(deg):
    steer = np.radians(deg)
    speed = lane_curve_speed_cap(steer, 0.323, 3.3)
    assert speed ** 2 * abs(np.tan(steer)) / 0.323 == pytest.approx(3.3)


def test_straight_and_disabled():
    assert np.isinf(lane_curve_speed_cap(0., .323, 3.3))
    assert np.isinf(lane_curve_speed_cap(.4, .323, 0.))


@pytest.mark.parametrize('mode,deg,enabled,expected', [
    ('LANE', 0, 3.3, 2.0),
    ('LANE', 20, 3.3, 1.71129),
    ('LANE', -20, 3.3, 1.71129),
    ('LANE', 20, 0., 2.0),
    ('WALL', 20, 3.3, 2.0),
    ('GAP', 20, 3.3, 2.0),
])
def test_only_lane_cap(mode, deg, enabled, expected):
    m = forced(
        mode, lane_max_lat_accel=enabled,
        lane_max_speed=2., max_speed=4.,
        ttc_cap_s=0., steer_guard_s=0.
    )
    m.on_scan(CLEAR_SCAN, ANGLES, 0.)
    m.on_command(Mode(mode), np.radians(deg), 2., 0.)
    out = m.output(0.)
    assert out.speed == pytest.approx(expected, abs=.002)


def test_existing_deceleration_ramp_is_preserved():
    m = forced(
        'LANE', lane_max_lat_accel=3.3,
        lane_max_speed=2., max_speed=4.,
        max_decel=6., ttc_cap_s=0.,
        steer_guard_s=0.
    )
    m.on_scan(CLEAR_SCAN, ANGLES, 0.)
    m.on_command(Mode.LANE, 0., 2., 0.)
    assert m.output(0.).speed == pytest.approx(2.)
    m.on_command(Mode.LANE, np.radians(25), 2., .01)
    assert m.output(.01).speed == pytest.approx(1.94)


def test_stop_still_overrides_curve_cap():
    m = forced('LANE', lane_max_lat_accel=3.3)
    assert m.output(0.).mode == Mode.STOP
    assert m.output(0.).speed == 0.