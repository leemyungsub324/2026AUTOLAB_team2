"""odom_sign: ①보낸 ERPM ②VESC 보고 ③odom 의 부호로 경우를 판정한다.

샘플은 1124_2058 bag (사람이 조이스틱으로 앞으로 몬 34초, odom 부호를 고치기 전).
"""
import pathlib

import numpy as np
import pytest

from control.core.odom_sign import CASES, UNKNOWN, classify_sign_case, driving_medians

SAMPLE = pathlib.Path(__file__).parents[3] / 'data' / 'samples' / '1124_2058' / 'drive.npz'
GAIN = 4614.0  # motor_3300.yaml 의 speed_to_erpm_gain


class TestClassify:

    @pytest.mark.parametrize('cmd, vesc, odom, case', [
        (2300.0, 2300.0, 0.5, 0),
        (2300.0, 2300.0, -0.5, 1),
        (2300.0, -2300.0, -0.5, 2),
        (2300.0, -2300.0, 0.5, 2),     # ②가 − 면 ③의 부호와 상관없이 VESC 문제
        (-2300.0, -2300.0, -0.5, 3),
    ])
    def test_table(self, cmd, vesc, odom, case):
        assert classify_sign_case(cmd, vesc, odom) == case

    @pytest.mark.parametrize('values', [
        (0.0, 2300.0, 0.5),            # 명령이 없었다
        (2300.0, 0.0, 0.0),            # 바퀴가 안 돌았다
        (2300.0, np.nan, 0.5),         # /sensors/core 가 없다
        (-2300.0, 2300.0, 0.5),        # 표에 없는 조합
    ])
    def test_unknown(self, values):
        assert classify_sign_case(*values) == UNKNOWN

    def test_every_case_has_a_message(self):
        for args in [(1, 1, 1), (1, 1, -1), (1, -1, -1), (-1, -1, -1), (0, 0, 0)]:
            assert classify_sign_case(*args) in CASES


class TestDrivingMedians:
    t = np.arange(0.0, 4.0, 0.02)

    def test_standstill_is_ignored(self):
        cmd = np.where(self.t >= 1.0, 2300.0, 0.0)  # 처음 1초는 정지
        odom = np.where(self.t >= 1.3, 0.5, 0.0)     # 0.3초 늦게 따라온다
        medians = driving_medians(self.t, cmd, self.t, cmd, self.t, odom, 300.0, 10)
        assert medians == pytest.approx((2300.0, 2300.0, 0.5))

    def test_no_driving_is_nan(self):
        zeros = np.zeros_like(self.t)
        assert np.all(np.isnan(driving_medians(self.t, zeros, self.t, zeros, self.t, zeros, 300.0, 10)))

    def test_missing_vesc_topic_is_nan(self):
        cmd = np.full_like(self.t, 2300.0)
        assert np.all(np.isnan(driving_medians(self.t, cmd, [], [], self.t, cmd, 300.0, 10)))


def test_1124_bag_is_case_1():
    # 이 bag 에는 ①②가 없다. ① = 명령 속도 × 게인, ② = 드라이버 식을 거꾸로 푼 값
    # (vesc_to_odom.cpp: odom = −ERPM / gain → ERPM = −odom × gain) 으로 만든다.
    d = np.load(SAMPLE)
    cmd, odom = d['cmd'], d['odom']
    medians = driving_medians(cmd[:, 0], cmd[:, 1] * GAIN,
                              odom[:, 0], -odom[:, 1] * GAIN,
                              odom[:, 0], odom[:, 1], 300.0, 10)
    assert classify_sign_case(*medians) == 1
