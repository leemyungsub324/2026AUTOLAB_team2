"""planner core: 중심선, 최소 곡률, 속도 프로파일, 측위 품질. 지도는 합성(링, 경기장 모양)이다."""
import cv2
import numpy as np
import pytest

from planner.core.centerline import (centerline, order_loop, prune_spurs, px_to_world, skeleton,
                                     world_to_px)
from planner.core.quality import overlap_ratio, scan_to_map, wall_mask
from planner.core.raceline import (arc_length, clearance_at, curvature, lap_time, limit_curvature,
                                   raceline, speed_profile)

RES = 0.05
ORIGIN = (-5.0, -5.0)
SIZE = 200          # 10 m × 10 m


def ring_map(r_in=2.0, r_out=3.2):
    """원점 가운데 링 통로. 폭 1.2 m."""
    free = np.zeros((SIZE, SIZE), bool)
    rows, cols = np.mgrid[0:SIZE, 0:SIZE]
    xy = px_to_world(rows.ravel(), cols.ravel(), ORIGIN, RES, SIZE).reshape(SIZE, SIZE, 2)
    r = np.hypot(xy[..., 0], xy[..., 1])
    free[(r > r_in) & (r < r_out)] = True
    return free


def stadium_map():
    """가로로 긴 경기장 모양 (직선 4 m + 반원 두 개), 폭 1.2 m. 코너를 깎으면 곡률이 줄어든다."""
    img = np.zeros((SIZE, SIZE), np.uint8)

    def draw(half_len, radius, value):
        a = world_to_px([[-half_len, 0.0]], ORIGIN, RES, SIZE)[0]
        b = world_to_px([[half_len, 0.0]], ORIGIN, RES, SIZE)[0]
        rpx = int(round(radius / RES))
        cv2.circle(img, (a[1], a[0]), rpx, value, -1)
        cv2.circle(img, (b[1], b[0]), rpx, value, -1)
        cv2.rectangle(img, (a[1], a[0] - rpx), (b[1], b[0] + rpx), value, -1)

    draw(2.0, 2.6, 1)
    draw(2.0, 1.4, 0)
    return img.astype(bool)


class TestCenterline:

    def test_ring_centerline_is_in_the_middle(self):
        xy, hw = centerline(ring_map(), ORIGIN, RES, (2.6, 0.0), np.pi / 2, ds=0.1, smooth_window=9)
        r = np.hypot(xy[:, 0], xy[:, 1])
        assert np.median(r) == pytest.approx(2.6, abs=0.06)
        assert np.median(hw) == pytest.approx(0.6, abs=0.06)

    def test_starts_at_the_start_and_goes_the_start_direction(self):
        # 반시계 출발 (위쪽). 두 번째 점은 y 가 더 크다.
        xy, _ = centerline(ring_map(), ORIGIN, RES, (2.6, 0.0), np.pi / 2, ds=0.1, smooth_window=9)
        assert np.hypot(*(xy[0] - [2.6, 0.0])) < 0.1
        assert xy[3, 1] > xy[0, 1]
        xy_cw, _ = centerline(ring_map(), ORIGIN, RES, (2.6, 0.0), -np.pi / 2, 0.1, 9)
        assert xy_cw[3, 1] < xy_cw[0, 1]

    def test_spacing_is_uniform(self):
        xy, _ = centerline(ring_map(), ORIGIN, RES, (2.6, 0.0), np.pi / 2, 0.1, 9)
        seg = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)
        assert seg.max() - seg.min() < 0.02

    def test_start_on_a_wall_is_an_error(self):
        with pytest.raises(ValueError):
            centerline(ring_map(), ORIGIN, RES, (0.0, 0.0), 0.0, 0.1, 9)

    def test_obstacle_inside_the_corridor_is_ignored(self):
        free = ring_map()
        rc = world_to_px([[0.0, 2.6]], ORIGIN, RES, SIZE)[0]
        free[rc[0] - 3:rc[0] + 3, rc[1] - 3:rc[1] + 3] = False      # 0.3 m 상자
        with pytest.raises(ValueError):
            centerline(free, ORIGIN, RES, (2.6, 0.0), np.pi / 2, 0.1, 9, max_hole_px=0)
        xy, _ = centerline(free, ORIGIN, RES, (2.6, 0.0), np.pi / 2, 0.1, 9, max_hole_px=200)
        assert np.median(np.hypot(xy[:, 0], xy[:, 1])) == pytest.approx(2.6, abs=0.06)

    def test_spurs_are_removed(self):
        img = np.zeros((40, 40), bool)
        cv2.circle(img.view(np.uint8), (20, 20), 12, 1, 1)
        img[20, 2:9] = True                      # 고리 밖으로 튀어나온 가지
        loop = prune_spurs(img)
        assert not loop[20, 2:6].any()
        assert len(order_loop(loop, (8, 20))) == loop.sum()

    def test_skeleton_is_thin(self):
        mask = np.zeros((30, 60), bool)
        mask[10:20, 5:55] = True
        sk = skeleton(mask)
        assert sk.sum() < 60 and sk[:, 30].sum() == 1


class TestRaceline:

    def test_ring_keeps_the_margin_from_both_walls(self):
        # 링에서는 점 수가 고정이라 안쪽(짧은 길)으로 조금 간다 (raceline.py 설명). 여유만 본다.
        center, hw = centerline(ring_map(), ORIGIN, RES, (2.6, 0.0), np.pi / 2, 0.1, 9)
        path = raceline(center, hw, margin=0.3, rounds=3, iterations=500)
        r = np.hypot(path[:, 0], path[:, 1])
        assert r.min() >= 2.0 + 0.3 - 0.06 and r.max() <= 3.2 - 0.3 + 0.06

    def test_stadium_corners_get_flatter(self):
        center, hw = centerline(stadium_map(), ORIGIN, RES, (0.0, 2.0), np.pi, 0.1, 9)
        path = raceline(center, hw, margin=0.25, rounds=3, iterations=800)
        assert np.abs(curvature(path)).max() < np.abs(curvature(center)).max()
        assert np.sum(curvature(path) ** 2) < 0.8 * np.sum(curvature(center) ** 2)

    def test_kappa_cap_flattens_square_corners(self):
        # 폭 1.2 m 의 네모 고리 통로 (차선 구간의 90° 코너). 중심선은 직각으로 꺾인다.
        # 상한 1.16 1/m (반경 0.86 m) 을 벽 여유 0.25 m 를 지키며 맞춘다.
        rows, cols = np.mgrid[0:SIZE, 0:SIZE]
        xy = px_to_world(rows.ravel(), cols.ravel(), ORIGIN, RES, SIZE).reshape(SIZE, SIZE, 2)
        inf_norm = np.maximum(np.abs(xy[..., 0]), np.abs(xy[..., 1]))
        free = (inf_norm > 1.4) & (inf_norm < 2.6)
        dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * RES
        t = np.linspace(-2.0, 2.0, 41)[:-1]
        square = np.vstack([np.c_[np.full(40, 2.0), t], np.c_[-t, np.full(40, 2.0)],
                            np.c_[np.full(40, -2.0), -t], np.c_[t, np.full(40, -2.0)]])
        assert np.abs(curvature(square)).max() > 3.0
        out = limit_curvature(square, dist, ORIGIN, RES, 1.16, 0.25, 0.1, 400)
        assert np.abs(curvature(out)).max() <= 1.16
        assert clearance_at(out, dist, ORIGIN, RES).min() >= 0.25 - RES

    def test_kappa_cap_on_the_stadium_is_a_no_op_when_already_below(self):
        center, hw = centerline(stadium_map(), ORIGIN, RES, (0.0, 2.0), np.pi, 0.1, 9)
        dist = np.full((SIZE, SIZE), 10.0)
        out = limit_curvature(center, dist, ORIGIN, RES, 10.0, 0.25, 0.1, 50)
        assert len(out) == pytest.approx(len(center), abs=2)

    def test_zero_width_keeps_the_centerline(self):
        center, hw = centerline(ring_map(), ORIGIN, RES, (2.6, 0.0), np.pi / 2, 0.1, 9)
        path = raceline(center, np.full(len(hw), 0.2), margin=0.3, rounds=2, iterations=100)
        assert np.allclose(path, center)


class TestSpeedProfile:

    def test_curvature_of_a_circle(self):
        t = np.linspace(0, 2 * np.pi, 200, endpoint=False)
        xy = np.column_stack([2.0 * np.cos(t), 2.0 * np.sin(t)])
        assert curvature(xy) == pytest.approx(np.full(200, 0.5), rel=1e-3)
        assert arc_length(xy)[1] == pytest.approx(4 * np.pi, rel=1e-3)

    def test_straight_reaches_v_max_and_corner_obeys_a_lat(self):
        kappa = np.r_[np.zeros(100), np.full(20, 1.0)]
        v = speed_profile(kappa, np.full(120, 0.1), v_max=3.0, a_lat=4.0, a_accel=2.0, a_brake=4.0)
        assert v[100:].max() == pytest.approx(2.0)          # √(4/1)
        assert v[50] == pytest.approx(3.0)

    def test_braking_and_accel_limits(self):
        kappa = np.r_[np.zeros(200), np.full(10, 4.0)]
        ds = np.full(210, 0.05)
        v = speed_profile(kappa, ds, 3.0, 4.0, 2.0, 4.0)
        dv2 = np.diff(v ** 2)
        assert dv2.max() <= 2 * 2.0 * 0.05 + 1e-9
        assert dv2.min() >= -2 * 4.0 * 0.05 - 1e-9

    def test_lap_time(self):
        assert lap_time(np.full(10, 2.0), np.full(10, 1.0)) == pytest.approx(5.0)


class TestQuality:

    def grid(self):
        occ = np.zeros((100, 100), bool)
        occ[:, 60] = True                  # x = 3.0 m 의 벽 (origin 0, 5 cm)
        return wall_mask(occ, 1)

    def scan(self):
        angles = np.radians(np.linspace(-30, 30, 61))
        return 2.0 / np.cos(angles), angles   # LiDAR 앞 2 m 의 벽

    def test_correct_pose_overlaps(self):
        pts = scan_to_map(*self.scan(), laser_pose=(1.0, 2.5, 0.0), range_max=6.0)
        assert overlap_ratio(pts, self.grid(), (0.0, 0.0), 0.05) > 0.9

    def test_wrong_pose_does_not(self):
        pts = scan_to_map(*self.scan(), laser_pose=(1.4, 2.5, 0.0), range_max=6.0)
        assert overlap_ratio(pts, self.grid(), (0.0, 0.0), 0.05) < 0.2

    def test_far_points_are_ignored(self):
        pts = scan_to_map(*self.scan(), laser_pose=(1.0, 2.5, 0.0), range_max=1.0)
        assert np.isnan(overlap_ratio(pts, self.grid(), (0.0, 0.0), 0.05))
