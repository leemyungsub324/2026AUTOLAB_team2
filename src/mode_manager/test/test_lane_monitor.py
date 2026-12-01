"""차선 감시 core (core/lane_monitor.py). 합성 통로와 11/24 BEV 샘플(data/samples/1124_bev)로 본다."""
import pathlib

import cv2
import numpy as np
import pytest
import yaml

from mode_manager.core.lane_monitor import (MonitorLatch, corridor_centers, lane_deviation,
                                            monitor_deviation, path_y_at, scan_to_base)
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, corridor, raycast, to_car_frame
from perception.core.tape import TapeParams, tape_points

ROOT = pathlib.Path(__file__).parents[3]
SAFE = yaml.safe_load((ROOT / 'src' / 'bringup' / 'config' / 'safe.yaml').read_text())
LANE = SAFE['lane_detector']['ros__parameters']
P = make_params()
XS = np.array(P.monitor_xs_m)
BAND, MIN_W, MAX_W = P.monitor_band_m, P.monitor_min_width_m, P.monitor_max_width_m


def walls(y_left, y_right, x0=0.0, x1=3.0, step=0.05):
    """x0~x1 에 y = y_left, y_right 인 벽 점 (base_link)."""
    x = np.arange(x0, x1 + 1e-9, step)
    return np.vstack([np.column_stack([x, np.full_like(x, y_left)]),
                      np.column_stack([x, np.full_like(x, y_right)])])


def centers(points):
    return corridor_centers(points, XS, BAND, MIN_W, MAX_W)


class TestScanToBase:

    def test_laser_offset_moves_points_to_the_rear_axle_frame(self):
        # LiDAR 가 후륜축 앞 0.27 m 에 있으면, 정면 1 m 의 점은 후륜축 기준 x = 1.27 m 다.
        pts = scan_to_base(np.array([1.0, 0.5]), np.array([0.0, np.pi / 2]), (0.27, 0.0))
        np.testing.assert_allclose(pts, [[1.27, 0.0], [0.27, 0.5]], atol=1e-12)

    def test_lateral_offset(self):
        pts = scan_to_base(np.array([1.0]), np.array([0.0]), (0.0, 0.1))
        np.testing.assert_allclose(pts, [[1.0, 0.1]])

    def test_invalid_beams_are_dropped(self):
        pts = scan_to_base(np.array([1.0, np.nan, np.inf]), np.zeros(3), (0.0, 0.0))
        assert pts.shape == (1, 2)

    def test_synthetic_corridor_is_centered_after_the_offset(self):
        # 폭 1.2 m 통로 가운데에 선 차. LiDAR 는 후륜축 앞 0.27 m.
        angles = beam_angles(360.0)
        ranges = raycast(angles, to_car_frame(corridor(1.2), x=0.27))
        c = centers(scan_to_base(ranges, angles, (0.27, 0.0)))
        assert np.all(np.isfinite(c))
        np.testing.assert_allclose(c, 0.0, atol=0.01)


class TestCorridorCenters:

    def test_symmetric_walls_give_zero(self):
        np.testing.assert_allclose(centers(walls(0.6, -0.6)), 0.0, atol=1e-12)

    def test_walls_shifted_left_move_the_center_left(self):
        np.testing.assert_allclose(centers(walls(0.7, -0.5)), 0.1, atol=1e-12)

    def test_nearest_point_on_each_side_is_the_wall(self):
        # 바깥에 다른 점(먼 벽)이 있어도 가장 가까운 점이 벽이다.
        pts = np.vstack([walls(0.6, -0.6), walls(1.5, -1.5)])
        np.testing.assert_allclose(centers(pts), 0.0, atol=1e-12)

    def test_one_wall_only_is_nan(self):
        x = np.arange(0.0, 3.0, 0.05)
        pts = np.column_stack([x, np.full_like(x, 0.6)])
        assert np.all(np.isnan(centers(pts)))

    @pytest.mark.parametrize('half', [0.3, 1.0])
    def test_width_outside_the_range_is_nan(self, half):
        # 폭 0.6 m (장애물이 좁힘) 와 2.0 m (먼 벽) 는 믿지 않는다.
        assert np.all(np.isnan(centers(walls(half, -half))))

    def test_only_points_inside_the_band_count(self):
        # 벽이 x 1.0~1.5 에만 있으면 그 근처 칸만 값이 있다.
        c = centers(walls(0.6, -0.6, x0=1.0, x1=1.5))
        assert np.isfinite(c[XS <= 1.5 + BAND]).all()
        assert np.isnan(c[XS > 1.5 + BAND]).all()

    def test_no_points(self):
        assert np.all(np.isnan(centers(np.empty((0, 2)))))


class TestPathAndDeviation:

    def test_interpolation(self):
        y = path_y_at([1.0, 2.0], [0.0, 0.2], [1.0, 1.5, 2.0])
        np.testing.assert_allclose(y, [0.0, 0.1, 0.2])

    def test_unsorted_path_is_sorted(self):
        y = path_y_at([2.0, 1.0], [0.2, 0.0], [1.5])
        np.testing.assert_allclose(y, [0.1])

    def test_outside_the_path_is_nan(self):
        y = path_y_at([1.0, 2.0], [0.0, 0.2], [0.9, 2.1])
        assert np.all(np.isnan(y))

    def test_empty_path_is_nan(self):
        assert np.all(np.isnan(path_y_at([], [], XS)))

    def test_median_of_valid_cells(self):
        c = np.array([0.0, 0.0, 0.0, np.nan, 0.5])
        m = np.array([0.1, 0.2, 0.3, 0.0, np.nan])
        assert lane_deviation(c, m, 3) == pytest.approx(0.2)

    def test_too_few_valid_cells_is_nan(self):
        c = np.array([0.0, 0.0, np.nan, np.nan])
        assert np.isnan(lane_deviation(c, np.zeros(4), 3))
        assert lane_deviation(c, np.zeros(4), 2) == 0.0

    def test_deviation_is_the_absolute_difference(self):
        assert lane_deviation(np.full(3, -0.1), np.full(3, 0.1), 3) == pytest.approx(0.2)

    def test_assembled_deviation_on_a_synthetic_scan(self):
        # 통로 가운데 y = 0, 모델은 y = 0.15 로 본다 → 편차 0.15.
        angles = beam_angles(360.0)
        ranges = raycast(angles, to_car_frame(corridor(1.2), x=0.27))
        dev = monitor_deviation(ranges, angles, (0.27, 0.0), XS, np.full(XS.size, 0.15), P)
        assert dev == pytest.approx(0.15, abs=0.01)


def tape_bev_points(name):
    tape = TapeParams(**{k: LANE[k] for k in TapeParams.__dataclass_fields__})
    bev = cv2.imread(str(ROOT / 'data' / 'samples' / '1124_bev' / name))
    points, _ = tape_points(bev, LANE['bev_x_range_m'], LANE['bev_y_range_m'],
                            LANE['bev_res_m'], tape)
    return points


@pytest.mark.parametrize('name', ['bright_2058_000000.png', 'dark_2123_000000.png'])
def test_real_tape_frame_gives_a_corridor(name):
    # 11/24 bag 의 BEV. 테이프 점(base_link)만으로 통로 가운데가 여러 칸에서 나와야 한다.
    points = tape_bev_points(name)
    c = centers(points)
    assert np.isfinite(c).sum() >= P.monitor_min_valid
    for x, center in zip(XS, c):
        if not np.isfinite(center):
            continue
        y = points[np.abs(points[:, 0] - x) <= BAND, 1]
        width = y[y > 0].min() - y[y < 0].max()
        assert MIN_W <= width <= MAX_W
        assert abs(center) < 0.3   # 차는 차선 안에 있다


def test_no_tape_frame_gives_no_corridor():
    assert np.all(np.isnan(centers(tape_bev_points('notape_2058_001028.png'))))


def latch():
    return MonitorLatch(P.monitor_dev_m, P.monitor_release_m, P.n_monitor_bad,
                        P.n_monitor_good, P.monitor_nan_release_s)


BAD, GOOD, MID = P.monitor_dev_m + 0.05, P.monitor_release_m - 0.02, \
    0.5 * (P.monitor_dev_m + P.monitor_release_m)
DT = 0.05


def run(m, devs, t0=0.0, suppressed=False):
    out = None
    for i, dev in enumerate(devs):
        out = m.step(dev, suppressed, t0 + i * DT)
    return out


class TestMonitorLatch:

    def test_engages_only_after_n_bad_in_a_row(self):
        m = latch()
        assert run(m, [BAD] * (P.n_monitor_bad - 1)) is False
        assert m.step(BAD, False, 1.0) is True

    def test_a_good_frame_resets_the_bad_count(self):
        m = latch()
        run(m, [BAD] * (P.n_monitor_bad - 1) + [GOOD] + [BAD] * (P.n_monitor_bad - 1))
        assert m.capped is False

    def test_threshold_itself_does_not_count_as_bad(self):
        m = latch()
        assert run(m, [P.monitor_dev_m] * 20) is False

    def test_releases_only_after_n_good_in_a_row(self):
        m = latch()
        run(m, [BAD] * P.n_monitor_bad)
        assert run(m, [GOOD] * (P.n_monitor_good - 1), t0=1.0) is True
        assert m.step(GOOD, False, 2.0) is False

    def test_hysteresis_between_release_and_engage(self):
        # 해제 기준과 걸림 기준 사이 값은 상한을 걸지도 풀지도 않는다.
        m = latch()
        assert run(m, [MID] * 50) is False
        run(m, [BAD] * P.n_monitor_bad, t0=5.0)
        assert run(m, [MID] * 50, t0=6.0) is True

    def test_suppressed_frames_freeze_the_counters(self):
        m = latch()
        run(m, [BAD] * (P.n_monitor_bad - 1))
        assert run(m, [BAD] * 50, t0=1.0, suppressed=True) is False   # 장애물 회피 중에는 걸리지 않는다
        assert m.step(BAD, False, 5.0) is True                         # 끝나면 세던 곳부터 이어 센다

    def test_suppressed_frames_do_not_release(self):
        m = latch()
        run(m, [BAD] * P.n_monitor_bad)
        assert run(m, [GOOD] * 50, t0=1.0, suppressed=True) is True

    def test_short_nan_keeps_the_state(self):
        m = latch()
        run(m, [BAD] * P.n_monitor_bad)
        t_nan = P.monitor_nan_release_s - 2 * DT
        assert run(m, [np.nan] * int(t_nan / DT), t0=1.0) is True

    def test_nan_for_long_releases(self):
        m = latch()
        run(m, [BAD] * P.n_monitor_bad)
        assert m.step(np.nan, False, 1.0) is True
        assert m.step(np.nan, False, 1.0 + P.monitor_nan_release_s) is False

    def test_nan_does_not_count_and_does_not_reset(self):
        m = latch()
        run(m, [BAD] * (P.n_monitor_bad - 1))
        run(m, [np.nan] * 3, t0=1.0)
        assert m.step(BAD, False, 2.0) is True

    def test_valid_frame_restarts_the_nan_timer(self):
        m = latch()
        run(m, [BAD] * P.n_monitor_bad)
        m.step(np.nan, False, 1.0)
        m.step(MID, False, 1.5)                       # 유효한 값이 끼면 NaN 시간은 처음부터
        m.step(np.nan, False, 1.6)
        assert m.step(np.nan, False, 1.6 + P.monitor_nan_release_s - DT) is True
