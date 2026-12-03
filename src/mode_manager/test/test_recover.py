"""RECOVER(AEB 교착 후진) 테스트. 순수 함수는 실제로 막혔던 시뮬 스캔으로도 검사한다."""
import pathlib

import numpy as np
import pytest

from mode_manager.core.recover import Recovery, free_side, rear_blocked
from perception.core.synth import beam_angles, box, corridor, raycast

ANGLES = beam_angles()
# 2026-12-02 autolab 시뮬, (5.30, 1.31) 101°. 오른쪽 덕트 통로가 왼쪽으로 꺾이는 곳에서
# 바깥(오른쪽) 덕트에 붙어 AEB 로 멈춘 채 앞 0.58 m 로 남아 풀리지 않았다.
KINK = pathlib.Path(__file__).parents[3] / 'data' / 'samples' / 'sim_autolab' / 'scan_kink_stuck.npy'


def load_kink():
    ranges, angles = np.load(KINK).T.astype(float)
    return ranges, angles


class TestFreeSide:

    def test_stuck_at_the_kink_the_free_side_is_left(self):
        ranges, angles = load_kink()
        assert free_side(ranges, angles, 90.0) == 1.0

    @pytest.mark.parametrize('box_y, expected', [(-0.3, 1.0), (0.3, -1.0)])
    def test_box_on_one_side_means_the_other_side_is_free(self, box_y, expected):
        ranges = raycast(ANGLES, np.vstack([corridor(2.0), box(0.4, box_y, 0.3, 0.3)]))
        assert free_side(ranges, ANGLES, 90.0) == expected

    def test_side_with_no_returns_counts_as_free(self):
        ranges = raycast(ANGLES, corridor(2.0))
        ranges[ANGLES > 0.0] = np.nan
        assert free_side(ranges, ANGLES, 90.0) == 1.0
        ranges = raycast(ANGLES, corridor(2.0))
        ranges[ANGLES < 0.0] = np.nan
        assert free_side(ranges, ANGLES, 90.0) == -1.0

    def test_symmetric_is_left(self):
        ranges = raycast(ANGLES, corridor(2.0))
        assert free_side(ranges, ANGLES, 90.0) == 1.0


class TestRearBlocked:

    def test_stuck_at_the_kink_the_rear_is_open(self):
        ranges, angles = load_kink()
        assert not rear_blocked(ranges, angles, 0.8, 0.25)

    def test_walls_beside_the_car_inside_the_box_block(self):
        ranges = raycast(ANGLES, corridor(0.4))  # 벽이 차 중심에서 0.2 m
        assert rear_blocked(ranges, ANGLES, 0.8, 0.25)

    def test_normal_corridor_does_not_block(self):
        ranges = raycast(ANGLES, corridor(1.2))
        assert not rear_blocked(ranges, ANGLES, 0.8, 0.25)

    def test_points_ahead_do_not_block(self):
        ranges = raycast(ANGLES, np.vstack([corridor(2.0), box(0.4, 0.0, 0.3, 0.3)]))
        assert not rear_blocked(ranges, ANGLES, 0.8, 0.25)

    def test_nan_is_ignored(self):
        assert not rear_blocked(np.full(ANGLES.size, np.nan), ANGLES, 0.8, 0.25)


MAX_STEER = np.radians(20.0)


def recovery(**overrides):
    values = dict(after_s=1.5, speed=0.4, dist=0.3, max_s=1.5, max_tries=3, reset_s=3.0)
    values.update(overrides)
    return Recovery(**values)


def start(rec, t0=0.0, side=1.0):
    """t0 에 AEB 가 작동해 after_s 뒤 후진을 시작시킨다."""
    assert not rec.on_aeb(t0, True, side, MAX_STEER)
    assert rec.on_aeb(t0 + rec.after_s, True, side, MAX_STEER)
    return t0 + rec.after_s


class TestRecovery:

    def test_waits_after_s_before_reversing(self):
        rec = recovery()
        assert not rec.on_aeb(0.0, True, 1.0, MAX_STEER)
        assert not rec.on_aeb(1.4, True, 1.0, MAX_STEER)
        assert rec.on_aeb(1.5, True, 1.0, MAX_STEER)
        assert rec.active and rec.tries == 1

    @pytest.mark.parametrize('side', [1.0, -1.0])
    def test_steers_away_from_the_free_side_so_the_nose_turns_to_it(self, side):
        # 후진(속도 −)에서 조향 − 면 차가 반시계로 돈다 = 머리가 왼쪽으로
        rec = recovery()
        start(rec, side=side)
        assert rec.steer == pytest.approx(-side * MAX_STEER)

    def test_does_not_start_when_the_rear_is_blocked(self):
        rec = recovery()
        rec.on_aeb(0.0, False, 1.0, MAX_STEER)
        assert not rec.on_aeb(5.0, False, 1.0, MAX_STEER)
        assert not rec.active and rec.tries == 0

    def test_stops_after_dist_by_odom(self):
        rec = recovery()
        t = start(rec)
        for _ in range(14):  # 0.4 m/s × 0.05 s × 14 = 0.28 m
            t += 0.05
            rec.on_reversing(t, -0.4, True)
        assert rec.active
        rec.on_reversing(t + 0.1, -0.4, True)  # 0.32 m (딱 0.30 m 은 부동소수 오차로 경계가 흔들린다)
        assert not rec.active

    def test_stops_after_max_s_when_the_car_does_not_move(self):
        rec = recovery()
        t = start(rec)
        rec.on_reversing(t + 1.4, 0.0, True)
        assert rec.active
        rec.on_reversing(t + 1.5, 0.0, True)
        assert not rec.active

    def test_without_odom_counts_the_commanded_speed(self):
        rec = recovery()
        t = start(rec)
        rec.on_reversing(t + 0.7, None, True)
        assert rec.active
        rec.on_reversing(t + 0.8, None, True)  # 0.4 × 0.8 = 0.32 m
        assert not rec.active

    def test_stops_when_the_rear_becomes_blocked(self):
        rec = recovery()
        t = start(rec)
        rec.on_reversing(t + 0.05, -0.4, False)
        assert not rec.active

    def test_waits_again_after_each_reverse_and_gives_up(self):
        rec = recovery(max_tries=2)
        t = start(rec)
        rec.on_reversing(t + 1.0, -0.4, True)  # 끝
        t += 1.0
        assert not rec.on_aeb(t + 1.0, True, 1.0, MAX_STEER)   # 다시 after_s 기다린다
        assert rec.on_aeb(t + 1.5, True, 1.0, MAX_STEER)       # 두 번째
        rec.on_reversing(t + 2.5, -0.4, True)
        assert rec.exhausted
        assert not rec.on_aeb(t + 10.0, True, 1.0, MAX_STEER)

    def test_tries_reset_only_after_staying_released(self):
        rec = recovery(max_tries=1)
        t = start(rec)
        rec.on_reversing(t + 1.0, -0.4, True)
        assert rec.exhausted
        rec.on_released(t + 2.0)
        rec.on_released(t + 4.0)
        assert rec.exhausted          # 2초만 풀렸다
        rec.on_aeb(t + 4.1, True, 1.0, MAX_STEER)  # 다시 막힘: 풀린 시간을 다시 잰다
        rec.on_released(t + 5.0)
        rec.on_released(t + 8.1)
        assert not rec.exhausted      # 3초 넘게 풀려 있었다
