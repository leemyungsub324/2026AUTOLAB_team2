"""drive_stats: 속도 명령과 /odom 비교. 샘플은 1124_2058 bag (사람이 조이스틱으로 몬 34초)."""
import pathlib

import numpy as np
import pytest

from control.core.drive_stats import (odom_sign, resample, response_lag, stall_events,
                                      tracking_ratio)

SAMPLE = pathlib.Path(__file__).parents[3] / 'data' / 'samples' / '1124_2058' / 'drive.npz'
DT = 0.02


def on_grid(cmd, odom):
    grid = np.arange(0.0, max(cmd[-1, 0], odom[-1, 0]), DT)
    return grid, resample(cmd[:, 0], cmd[:, 1], grid), resample(odom[:, 0], odom[:, 1], grid)


def step(grid, t_on, value):
    return np.where(grid >= t_on, value, 0.0)


class TestSynthetic:
    grid = np.arange(0.0, 6.0, DT)

    def test_resample_holds_the_last_value(self):
        out = resample([1.0, 2.0], [5.0, 7.0], np.array([0.5, 1.0, 1.5, 2.5]))
        assert list(out) == [0.0, 5.0, 5.0, 7.0]

    def test_lag_of_a_delayed_copy(self):
        cmd = step(self.grid, 1.0, 0.5) - step(self.grid, 4.0, 0.5)
        odom = step(self.grid, 1.4, 0.5) - step(self.grid, 4.4, 0.5)
        assert response_lag(self.grid, cmd, odom) == pytest.approx(0.4, abs=DT)

    def test_ratio_of_a_scaled_copy(self):
        cmd = step(self.grid, 1.0, 0.6)
        assert tracking_ratio(self.grid, cmd, 0.9 * cmd, 0.0) == pytest.approx(0.9)

    def test_ratio_is_nan_without_a_steady_command(self):
        cmd = 0.5 + 0.2 * np.sin(self.grid * 6)
        assert np.isnan(tracking_ratio(self.grid, cmd, cmd, 0.0))

    def test_sign_follows_odom(self):
        cmd = step(self.grid, 1.0, 0.6)
        assert odom_sign(cmd, cmd) == 1
        assert odom_sign(cmd, -cmd) == -1
        assert odom_sign(np.zeros_like(cmd), cmd) == 0

    def test_stall_is_command_without_motion(self):
        cmd = step(self.grid, 1.0, 0.25)
        odom = step(self.grid, 2.0, 0.25)  # 1초 동안 안 움직였다
        (start, end, v), = stall_events(self.grid, cmd, odom)
        assert start == pytest.approx(1.0, abs=DT) and end == pytest.approx(2.0, abs=2 * DT)
        assert v == pytest.approx(0.25)


class TestBag1124_2058:
    """11/24 실차 bag. 숫자는 scripts/speed_report.py 의 출력과 같다."""

    cmd = np.load(SAMPLE)['cmd']
    odom = np.load(SAMPLE)['odom']

    def test_odom_is_negative_while_driving_forward(self):
        # 11/24 의 알려진 문제: 앞으로 가는데 /odom 이 − 다. 고치면 이 샘플을 새 bag 으로 바꾼다
        grid, c, o = on_grid(self.cmd, self.odom)
        assert odom_sign(c, o) == -1

    def test_low_speed_commands_stall(self):
        # 0.3 m/s 아래 명령, 특히 크게 꺾었을 때 바퀴가 0.3초 넘게 안 돈다
        grid, c, o = on_grid(self.cmd, self.odom)
        events = stall_events(grid, c, o)
        assert len(events) >= 2
        assert all(v < 0.35 for _, _, v in events)

    def test_odom_follows_within_half_a_second(self):
        grid, c, o = on_grid(self.cmd, self.odom)
        assert response_lag(grid, c, -o) < 0.5
