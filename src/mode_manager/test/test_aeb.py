"""AEB 테스트."""
import pathlib

import numpy as np
import pytest

from mode_manager.core.aeb import AebLatch, front_distance, path_ttc, valid_ratio
from perception.core.synth import beam_angles, box, corridor, raycast


SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'
WHEELBASE, LIDAR_X, HALF_WIDTH = 0.323, 0.27, 0.2


def ttc(ranges, angles, speed, steer=0.0, margin=0.0, fov_deg=180.0):
    return path_ttc(ranges, angles, speed, steer, WHEELBASE, LIDAR_X, HALF_WIDTH, margin, fov_deg)


class TestPathTtc:
    ANGLES = np.radians(np.array([-60.0, 0.0, 60.0]))

    def test_head_on(self):
        # LiDAR 앞 2 m, 앞끝 = LiDAR(margin 0) → 남은 거리 2 m
        ranges = np.array([np.nan, 2.0, np.nan])
        assert ttc(ranges, self.ANGLES, 2.0) == pytest.approx(1.0)

    def test_margin_is_subtracted(self):
        ranges = np.array([np.nan, 2.0, np.nan])
        assert ttc(ranges, self.ANGLES, 2.0, margin=0.5) == pytest.approx(0.75)

    def test_inside_margin_is_zero_not_negative(self):
        ranges = np.array([np.nan, 0.1, np.nan])
        assert ttc(ranges, self.ANGLES, 2.0, margin=0.5) == 0.0

    @pytest.mark.parametrize('speed', [0.0, -1.0])
    def test_not_moving_forward_is_infinite(self, speed):
        assert ttc(np.ones(3), self.ANGLES, speed) == np.inf

    def test_nan_is_ignored(self):
        assert ttc(np.full(3, np.nan), self.ANGLES, 2.0) == np.inf

    def test_points_off_the_straight_path_are_ignored(self):
        # 예전 방식은 60° 방향 2 m 를 TTC 2초로 봤다. 직진 경로(반폭 0.2 m) 밖이다.
        ranges = np.array([np.nan, np.nan, 2.0])
        assert ttc(ranges, self.ANGLES, 2.0) == np.inf

    def test_box_on_the_curved_path_is_seen_only_when_turning_toward_it(self):
        # 왼쪽 앞의 박스. 후륜축 기준 (1.0, 0.6) 은 반지름 R 원 위에 있다: x² + (y − R)² = R²
        x, y = 1.0, 0.6
        radius = (x ** 2 + y ** 2) / (2.0 * y)
        steer = np.arctan(WHEELBASE / radius)
        angles = beam_angles()
        ranges = raycast(angles, box(x - LIDAR_X, y, 0.1, 0.1))
        assert ttc(ranges, angles, 1.0, steer=0.0) == np.inf
        assert ttc(ranges, angles, 1.0, steer=-steer) == np.inf     # 반대로 꺾으면 경로 밖
        turning = ttc(ranges, angles, 1.0, steer=steer)
        arc = radius * np.arctan2(x, radius - y)                     # 후륜축이 박스까지 도는 호
        assert turning == pytest.approx(arc - LIDAR_X, abs=0.1)

    def test_beams_outside_fov_are_ignored(self):
        ranges = np.array([np.nan, 2.0, np.nan])
        angles = np.radians(np.array([-60.0, 40.0, 60.0]))
        assert ttc(ranges, angles, 2.0, fov_deg=60.0) == np.inf

    def test_driving_along_a_corridor_does_not_look_like_a_crash(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.2))
        assert ttc(ranges, angles, 1.5, margin=0.1, fov_deg=60.0) == np.inf

    def test_real_scan_wall_at_fov_edge(self):
        # 1201_2021 23.27초. 왼쪽 30° 0.5 m 의 덕트에 AEB 가 걸렸다. 그때 조향은 왼쪽 2.4° 로
        # 그 벽 쪽이었으니 멈춘 것이 맞다. 직진 중이었다면 경로 밖이라 멈추지 않아야 한다.
        ranges, angles = np.load(SAMPLES / '1201_2021' / 'scan_aeb_edge.npy').T.astype(float)
        engage = 0.6   # safe.yaml ttc_engage_s
        assert ttc(ranges, angles, 0.71, steer=np.radians(2.4), margin=0.15, fov_deg=60.0) < engage
        assert ttc(ranges, angles, 0.71, steer=0.0, margin=0.15, fov_deg=60.0) > engage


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


class TestValidRatio:

    def test_counts_single_beams_without_fill(self):
        angles = np.radians(np.array([-10.0, 0.0, 10.0, 100.0]))
        ranges = np.array([1.0, np.nan, np.nan, 1.0])
        assert valid_ratio(ranges, angles, 60.0, 0.0) == pytest.approx(1.0 / 3.0)

    def test_fill_counts_beams_next_to_a_valid_one(self):
        angles = np.radians(np.arange(-30.0, 31.0, 1.0))
        ranges = np.full(angles.size, np.nan)
        ranges[::5] = 1.0                      # 5° 마다 한 빔만 유효
        assert valid_ratio(ranges, angles, 60.0, 0.0) < 0.25
        assert valid_ratio(ranges, angles, 60.0, 3.0) == pytest.approx(1.0)

    def test_dead_lidar_stays_blind_with_fill(self):
        angles = beam_angles()
        assert valid_ratio(np.full(angles.size, np.nan), angles, 60.0, 3.0) == 0.0

    def test_real_duct_scan_is_not_blind_with_fill(self):
        # 1201_2018 39.1초: 덕트 통로 정면 ±30° 유효 빔 2.4%. 예전 규칙(5% 미만)이면 STOP 이었다.
        ranges, angles = np.load(SAMPLES / '1201_2018' / 'scan_blind.npy').T.astype(float)
        assert valid_ratio(ranges, angles, 60.0, 0.0) < 0.05
        assert valid_ratio(ranges, angles, 60.0, 3.0) >= 0.05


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
