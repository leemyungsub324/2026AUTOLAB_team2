"""모터 시뮬 테스트. limits.py 는 하드웨어·컨트롤 담당 계약 테스트(xfail), lap.py 는 구현 완료."""
import pathlib

import numpy as np
import pytest
import yaml

from motor_sim.compare import compare, to_markdown
from motor_sim.lap import race_time, speed_limits, speed_profile
from motor_sim.limits import a_max, v_max

CONFIG = pathlib.Path(__file__).parent / 'vehicle.yaml'
not_implemented = pytest.mark.xfail(raises=NotImplementedError)


@not_implemented
class TestLimits:

    def test_v_max_formula(self):
        # 11.1 V / 0.003 = 3700 rad/s → 기어비 10 → 370 rad/s × 0.05 m = 18.5 m/s
        assert v_max(11.1, 0.003, 10.0, 0.05) == pytest.approx(18.5)

    def test_a_max_formula(self):
        # 0.003 × 40 A = 0.12 N·m → × 10 = 1.2 N·m → ÷ 0.05 m = 24 N → ÷ 3 kg = 8 m/s²
        assert a_max(0.003, 40.0, 10.0, 3.0, 0.05) == pytest.approx(8.0)

    def test_lower_kv_motor_is_slower_but_accelerates_harder(self):
        low_kv, high_kv = 0.002894, 0.002329   # 3300 kV, 4100 kV
        assert v_max(11.1, low_kv, 10.0, 0.05) < v_max(11.1, high_kv, 10.0, 0.05)
        assert a_max(low_kv, 40.0, 10.0, 3.5, 0.05) > a_max(high_kv, 40.0, 10.0, 3.5, 0.05)

    def test_higher_gear_ratio_trades_speed_for_acceleration(self):
        assert v_max(11.1, 0.003, 12.0, 0.05) < v_max(11.1, 0.003, 8.0, 0.05)
        assert a_max(0.003, 40.0, 12.0, 3.5, 0.05) > a_max(0.003, 40.0, 8.0, 3.5, 0.05)

    def test_comparison_table_has_a_row_for_every_motor_and_gear(self):
        with open(CONFIG) as f:
            config = yaml.safe_load(f)
        rows = compare(config)
        assert len(rows) == len(config['motors']) * len(config['gear_ratios'])
        assert to_markdown(rows, config['laps']).count('\n') == len(rows) + 1


class TestLap:

    def test_straight_from_rest_matches_constant_acceleration(self):
        # 가속 2 m/s² 로 16 m: t = sqrt(2 × 16 / 2) = 4 s
        seconds = race_time([{'length': 16.0}], 1, v_top=100.0, a_accel=2.0, a_brake=5.0,
                            a_lat=4.0)
        assert seconds == pytest.approx(4.0, rel=0.01)

    def test_top_speed_caps_the_straight(self):
        # 2 m/s 까지 1 s 동안 1 m, 나머지 9 m 는 4.5 s
        seconds = race_time([{'length': 10.0}], 1, v_top=2.0, a_accel=2.0, a_brake=5.0,
                            a_lat=4.0)
        assert seconds == pytest.approx(5.5, rel=0.01)

    def test_corner_speed_comes_from_lateral_acceleration(self):
        limits = speed_limits([{'radius': 1.0, 'angle_deg': 90}], 10.0, a_lat=4.0, step=0.01)
        assert limits == pytest.approx(2.0)
        assert len(limits) == 157   # 길이 π/2 m

    def test_segment_speed_limit_is_respected(self):
        limits = speed_limits([{'length': 1.0, 'v_limit': 1.2}], 10.0, a_lat=4.0, step=0.01)
        assert limits == pytest.approx(1.2)

    def test_car_brakes_before_a_slow_corner(self):
        limits = speed_limits(
            [{'length': 5.0}, {'radius': 0.5, 'angle_deg': 90}], 10.0, a_lat=4.0, step=0.01)
        speed = speed_profile(limits, a_accel=3.0, a_brake=5.0, step=0.01)
        corner_entry = 500
        assert speed[corner_entry] == pytest.approx(np.sqrt(2.0), abs=0.01)
        assert speed[corner_entry - 50] > speed[corner_entry]       # 코너 앞에서 감속 중
        assert np.all(np.diff(speed ** 2) <= 2.0 * 3.0 * 0.01 + 1e-9)

    def test_more_acceleration_is_faster_on_a_twisty_track(self):
        track = [{'length': 2.0}, {'radius': 0.6, 'angle_deg': 180}] * 2
        slow = race_time(track, 3, v_top=8.0, a_accel=2.0, a_brake=5.0, a_lat=4.0)
        quick = race_time(track, 3, v_top=6.0, a_accel=4.0, a_brake=5.0, a_lat=4.0)
        assert quick < slow   # 최고 속도가 낮아도 가속이 크면 더 빠르다
