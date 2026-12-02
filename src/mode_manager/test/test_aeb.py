"""AEB 테스트."""
import numpy as np
import pytest

from mode_manager.core.aeb import AebLatch, front_distance, min_ttc, valid_ratio
from perception.core.synth import beam_angles, box, corridor, raycast


class TestMinTtc:
    ANGLES = np.radians(np.array([-60.0, 0.0, 60.0]))

    def test_head_on(self):
        ranges = np.array([np.nan, 2.0, np.nan])
        assert min_ttc(ranges, self.ANGLES, 2.0, 180.0, 0.0) == pytest.approx(1.0)

    def test_margin_is_subtracted(self):
        ranges = np.array([np.nan, 2.0, np.nan])
        assert min_ttc(ranges, self.ANGLES, 2.0, 180.0, 0.5) == pytest.approx(0.75)

    def test_inside_margin_is_zero_not_negative(self):
        ranges = np.array([np.nan, 0.1, np.nan])
        assert min_ttc(ranges, self.ANGLES, 2.0, 180.0, 0.5) == 0.0

    def test_angled_beam_closes_slower(self):
        ranges = np.array([np.nan, np.nan, 2.0])
        assert min_ttc(ranges, self.ANGLES, 2.0, 180.0, 0.0) == pytest.approx(2.0)

    @pytest.mark.parametrize('speed', [0.0, -1.0])
    def test_not_moving_forward_is_infinite(self, speed):
        assert min_ttc(np.ones(3), self.ANGLES, speed, 180.0, 0.0) == np.inf

    def test_denormal_speed_is_infinite_without_warning(self):
        # 서 있는 시뮬 차의 odom 이 1e-323 으로 들어와 overflow 경고가 쏟아졌다 (2026-12-02)
        ranges = np.array([np.nan, 0.5, np.nan])
        with np.errstate(all='raise'):
            assert min_ttc(ranges, self.ANGLES, 1e-323, 180.0, 0.0) == np.inf

    def test_nan_is_ignored(self):
        assert min_ttc(np.full(3, np.nan), self.ANGLES, 2.0, 180.0, 0.0) == np.inf

    def test_beams_outside_fov_are_ignored(self):
        ranges = np.array([0.1, 2.0, 0.1])
        assert min_ttc(ranges, self.ANGLES, 2.0, 60.0, 0.0) == pytest.approx(1.0)

    def test_driving_along_a_corridor_does_not_look_like_a_crash(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.2))
        assert min_ttc(ranges, angles, 1.5, 60.0, 0.1) > 0.4


class TestFrontDistance:

    def test_box_ahead(self):
        angles = beam_angles()
        ranges = raycast(angles, np.vstack([corridor(2.0), box(1.5, 0.0, 0.4, 0.4)]))
        assert front_distance(ranges, angles, 0.2) == pytest.approx(1.3, abs=1e-3)

    def test_side_walls_are_outside_the_path(self):
        angles = beam_angles()
        assert front_distance(raycast(angles, corridor(2.0)), angles, 0.2) == np.inf

    def test_points_behind_are_ignored(self):
        angles = beam_angles(360.0)
        ranges = raycast(angles, box(-1.0, 0.0, 0.2, 0.2))
        assert front_distance(ranges, angles, 0.2) == np.inf


def test_valid_ratio():
    angles = np.radians(np.array([-10.0, 0.0, 10.0, 100.0]))
    ranges = np.array([1.0, np.nan, np.nan, 1.0])
    assert valid_ratio(ranges, angles, 60.0) == pytest.approx(1.0 / 3.0)


class TestAebLatch:
    ENGAGE_TTC = 0.4
    SAFE, DANGER = 5.0, 0.1
    CLEAR, BLOCKED = 2.0, 0.3

    def latch(self):
        return AebLatch(
            ttc_engage_s=self.ENGAGE_TTC, n_engage=2, hold_s=1.0, clear_dist=0.6, n_release=2)

    def test_engages_after_n_frames(self):
        latch = self.latch()
        assert latch.update(self.DANGER, self.BLOCKED, 0.0) is False
        assert latch.update(self.DANGER, self.BLOCKED, 0.05) is True

    def test_single_noisy_frame_does_not_engage(self):
        latch = self.latch()
        latch.update(self.DANGER, self.CLEAR, 0.0)
        latch.update(self.SAFE, self.CLEAR, 0.05)
        assert latch.update(self.DANGER, self.CLEAR, 0.1) is False

    def engaged(self):
        latch = self.latch()
        latch.update(self.DANGER, self.BLOCKED, 0.0)
        latch.update(self.DANGER, self.BLOCKED, 0.0)
        return latch

    def test_stays_engaged_when_stopped_in_front_of_obstacle(self):
        # 멈추면 TTC는 inf다. TTC만 보면 바로 해제되어 장애물로 다가간다.
        latch = self.engaged()
        for t in np.arange(0.0, 10.0, 0.05):
            assert latch.update(np.inf, self.BLOCKED, t) is True

    def test_holds_for_minimum_time_even_if_clear(self):
        latch = self.engaged()
        assert latch.update(np.inf, self.CLEAR, 0.1) is True
        assert latch.update(np.inf, self.CLEAR, 0.9) is True

    def test_releases_after_hold_and_clear_frames(self):
        latch = self.engaged()
        assert latch.update(np.inf, self.CLEAR, 1.0) is True
        assert latch.update(np.inf, self.CLEAR, 1.05) is False

    def test_can_engage_again_after_release(self):
        latch = self.engaged()
        latch.update(np.inf, self.CLEAR, 1.0)
        latch.update(np.inf, self.CLEAR, 1.05)
        assert latch.update(self.DANGER, self.BLOCKED, 1.1) is False
        assert latch.update(self.DANGER, self.BLOCKED, 1.15) is True
