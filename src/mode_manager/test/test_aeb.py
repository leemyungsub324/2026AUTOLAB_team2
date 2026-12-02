"""AEB 테스트."""
import numpy as np
import pytest

from mode_manager.core.aeb import AebLatch, front_distance, min_ttc, path_ttc, valid_ratio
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



class TestPathTtc:
    """지금 조향으로 갈 길(원호, 반폭 HW) 안의 점만 보는 TTC. 2026-12-02 시뮬에서 박스 옆을 지나는데
    min_ttc 가 0.6 s 로 AEB 를 건 일을 막는다."""

    LIDAR_X = 0.27
    MARGIN = 0.15
    HW = 0.2
    WHEELBASE = 0.323

    def ttc(self, ranges, angles, speed=1.0, steer_deg=0.0):
        curvature = np.tan(np.radians(steer_deg)) / self.WHEELBASE
        return path_ttc(ranges, angles, speed, curvature, self.HW, self.LIDAR_X, self.MARGIN)

    def test_head_on(self):
        angles = np.radians(np.array([0.0]))
        assert self.ttc(np.array([1.15]), angles) == pytest.approx(1.0)  # 1.15 - 0.15 m, 1 m/s

    def test_box_beside_the_path_is_ignored(self):
        # 차 옆 0.35 m 를 지나칠 박스. 예전 min_ttc 는 0.6 s 안쪽으로 잡았다
        angles = beam_angles()
        ranges = raycast(angles, box(0.85, 0.47, 0.25, 0.25))
        assert min_ttc(ranges, angles, 1.0, 60.0, self.MARGIN) < 0.8
        assert self.ttc(ranges, angles) == np.inf

    def test_box_on_the_path_is_seen(self):
        angles = beam_angles()
        ranges = raycast(angles, box(0.85, 0.1, 0.25, 0.25))
        assert self.ttc(ranges, angles) == pytest.approx(0.85 - 0.125 - self.MARGIN, abs=0.02)

    @pytest.mark.parametrize('side', [1.0, -1.0])
    def test_point_on_the_turning_arc_is_seen_only_when_turning(self, side):
        # 20° 로 꺾으면 R = 0.887 m. 후륜축에서 45° 돈 지점 (R sin45, R(1 - cos45))
        radius = self.WHEELBASE / np.tan(np.radians(20.0))
        x = radius * np.sin(np.pi / 4) - self.LIDAR_X
        y = side * radius * (1.0 - np.cos(np.pi / 4))
        ranges, angles = np.array([np.hypot(x, y)]), np.array([np.arctan2(y, x)])
        assert self.ttc(ranges, angles, steer_deg=0.0) == np.inf
        arc = radius * np.pi / 4
        expected = arc - self.LIDAR_X - self.MARGIN
        assert self.ttc(ranges, angles, steer_deg=side * 20.0) == pytest.approx(expected, abs=1e-6)

    def test_point_inside_the_turning_circle_is_ignored(self):
        # 왼쪽으로 크게 돌 때, 안쪽 덕트 모서리는 차 몸체(반지름 R - 0.155 밖)보다 안에 있어 닿지 않는다
        radius = self.WHEELBASE / np.tan(np.radians(20.0))
        r_point = radius - self.HW - 0.05
        x, y = r_point * np.sin(0.6), radius - r_point * np.cos(0.6)
        ranges = np.array([np.hypot(x - self.LIDAR_X, y)])
        angles = np.array([np.arctan2(y, x - self.LIDAR_X)])
        assert self.ttc(ranges, angles, steer_deg=20.0) == np.inf

    def test_points_beside_the_car_body_are_ignored(self):
        # LiDAR 보다 뒤(차체 옆)의 벽은 부딪힐 앞이 아니다
        angles = np.radians(np.array([100.0, -100.0]))
        assert self.ttc(np.array([0.18, 0.18]), angles) == np.inf

    @pytest.mark.parametrize('speed', [0.0, -0.4])
    def test_not_moving_forward_is_infinite(self, speed):
        assert self.ttc(np.array([0.5]), np.array([0.0]), speed=speed) == np.inf

    def test_denormal_speed_is_infinite_without_warning(self):
        with np.errstate(all='raise'):
            assert self.ttc(np.array([0.5]), np.array([0.0]), speed=1e-323) == np.inf

    def test_nan_is_ignored(self):
        assert self.ttc(np.array([np.nan]), np.array([0.0])) == np.inf

    def test_driving_along_a_corridor_does_not_look_like_a_crash(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(0.8))
        assert self.ttc(ranges, angles, speed=2.0) == np.inf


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
