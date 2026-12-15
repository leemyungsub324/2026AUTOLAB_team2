"""고전 차선 검출 계약 테스트. (카메라 담당) 구현하면 xfail이 pass나 fail로 바뀐다.

BEV 그림을 지면 좌표로 직접 그려서 넣는다. 실제 트랙 이미지가 생기면 data/samples/ 의
이미지를 쓰는 테스트를 여기에 더한다.
"""
import cv2
import numpy as np
import pytest

from perception.core.camera import grid_size, ground_to_grid
import pathlib

from perception.core.lane import (LaneParams, _fit, _group_components, _line_func, _pair_consistent, _pick_side, lane_mask, lane_waypoints,
                                  waypoints_from_lines)

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

YELLOW_BGR = (0, 220, 240)  # HSV로 H≈29
FLOOR_BGR = (128, 128, 128)
LANE_WIDTH = 0.8
DISTS = [0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]
PARAMS = LaneParams(
    calib_file='', cam_height_m=0.18, cam_pitch_deg=6.0, cam_x_m=0.25,
    bev_x_range_m=[0.2, 4.0], bev_y_range_m=[-1.5, 1.5], bev_res_m=0.01,
    hsv_low=[20, 80, 80], hsv_high=[35, 255, 255], min_pixels=200,
    lane_width_m=LANE_WIDTH, waypoint_dists_m=DISTS, follow_side='center',
    pair_width_tol_m=0.25)
BEV = (PARAMS.bev_x_range_m, PARAMS.bev_y_range_m, PARAMS.bev_res_m)
WIDTH, HEIGHT = grid_size(*BEV)


def to_pixels(points):
    return np.round(ground_to_grid(points, *BEV)).astype(np.int32)


def draw_bev(offset=0.0, heading_deg=0.0, left=True, right=True, color=YELLOW_BGR):
    """차선 중심선이 y = offset + tan(heading)·x 인 직선 차선을 그린다.

    offset > 0 이면 차선이 차의 왼쪽에 있다. heading > 0 이면 차선이 왼쪽으로 뻗는다.
    """
    img = np.full((HEIGHT, WIDTH, 3), FLOOR_BGR, dtype=np.uint8)
    slope = np.tan(np.radians(heading_deg))
    x = np.array([0.3, 3.5])
    for present, side in ((left, 0.5), (right, -0.5)):
        if present:
            y = offset + slope * x + side * LANE_WIDTH
            ends = to_pixels(np.column_stack([x, y]))
            cv2.line(img, tuple(ends[0]), tuple(ends[1]), color, 5)
    return img


def waypoints_of(img):
    return lane_waypoints(lane_mask(img, PARAMS), PARAMS)


class TestLaneMask:

    def test_output_shape_and_values(self):
        mask = lane_mask(draw_bev(), PARAMS)
        assert mask.shape == (HEIGHT, WIDTH)
        assert mask.dtype == np.uint8
        assert set(np.unique(mask)) <= {0, 255}

    def test_finds_yellow_tape(self):
        u, v = to_pixels([[1.0, 0.4]])[0]
        assert lane_mask(draw_bev(), PARAMS)[v, u] == 255

    def test_ignores_the_floor(self):
        u, v = to_pixels([[1.0, 0.0]])[0]
        assert lane_mask(draw_bev(), PARAMS)[v, u] == 0

    def test_ignores_white_reflections(self):
        assert lane_mask(draw_bev(color=(255, 255, 255)), PARAMS).sum() == 0

    def test_ignores_the_black_area_the_camera_cannot_see(self):
        assert lane_mask(np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8), PARAMS).sum() == 0


class TestLaneWaypoints:

    def test_centered_car_gets_points_straight_ahead(self):
        xs, ys, valid, num_lines = waypoints_of(draw_bev())
        assert valid and num_lines == 2
        assert len(xs) == len(ys) == len(DISTS)
        assert np.asarray(xs) == pytest.approx(DISTS, abs=0.05)
        assert np.asarray(ys) == pytest.approx(0.0, abs=0.03)

    def test_points_are_ordered_near_to_far(self):
        xs, _, _, _ = waypoints_of(draw_bev())
        assert np.all(np.diff(xs) > 0.0)

    def test_lane_on_the_left_gives_positive_y(self):
        _, ys, valid, _ = waypoints_of(draw_bev(offset=0.15))
        assert valid
        assert np.asarray(ys) == pytest.approx(0.15, abs=0.03)

    def test_lane_on_the_right_gives_negative_y(self):
        _, ys, valid, _ = waypoints_of(draw_bev(offset=-0.15))
        assert valid
        assert np.asarray(ys) == pytest.approx(-0.15, abs=0.03)

    def test_lane_turning_left_moves_far_points_left(self):
        _, ys, valid, _ = waypoints_of(draw_bev(heading_deg=10.0))
        assert valid
        assert ys[-1] > ys[0] > 0.0
        assert ys[-1] == pytest.approx(2.0 * np.sin(np.radians(10.0)), abs=0.06)

    def test_lane_turning_right_moves_far_points_right(self):
        _, ys, valid, _ = waypoints_of(draw_bev(heading_deg=-10.0))
        assert valid
        assert ys[-1] < ys[0] < 0.0

    def test_no_lines_is_invalid(self):
        xs, ys, valid, num_lines = waypoints_of(draw_bev(left=False, right=False))
        assert not valid
        assert num_lines == 0
        assert len(xs) == 0 and len(ys) == 0

    def test_only_left_line_offsets_by_half_lane_width(self):
        _, ys, valid, num_lines = waypoints_of(draw_bev(right=False))
        assert valid and num_lines == 1
        assert np.asarray(ys) == pytest.approx(0.0, abs=0.04)

    def test_only_right_line_offsets_by_half_lane_width(self):
        _, ys, valid, num_lines = waypoints_of(draw_bev(left=False))
        assert valid and num_lines == 1
        assert np.asarray(ys) == pytest.approx(0.0, abs=0.04)

    def test_small_blob_is_not_a_line(self):
        img = draw_bev(left=False, right=False)
        u, v = to_pixels([[1.0, 0.4]])[0]
        cv2.circle(img, (int(u), int(v)), 4, YELLOW_BGR, -1)   # 약 50 px < min_pixels
        _, _, valid, num_lines = waypoints_of(img)
        assert not valid and num_lines == 0


SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'


def draw_tilted_line(heading_deg, offset):
    """중심선 y = tan(heading)·x 에서 법선 방향으로 offset 떨어진 테이프 한 줄 (폭이 일정한 실제 차선과 같다)."""
    img = np.full((HEIGHT, WIDTH, 3), FLOOR_BGR, dtype=np.uint8)
    h = np.radians(heading_deg)
    s = np.array([0.0, 3.5])
    pts = np.column_stack([s * np.cos(h) - offset * np.sin(h), s * np.sin(h) + offset * np.cos(h)])
    ends = to_pixels(pts)
    cv2.line(img, tuple(ends[0]), tuple(ends[1]), YELLOW_BGR, 5)
    return img


class TestOneLineOffsetsAlongItsNormal:
    """12/10: 한 선만 보이면 그 선의 법선 방향으로 lane_width/2 옮긴다. 예전(y 방향)은 기운 선에서
    중심선이 그 선 쪽으로 half·(1 − cos θ) 만큼 붙었다. 코너의 90 % 가 한 선이었다 (1210_1739)."""

    @pytest.mark.parametrize('heading', [30.0, -30.0])
    @pytest.mark.parametrize('side', [0.5, -0.5])
    def test_tilted_single_line_gives_the_true_center(self, heading, side):
        xs, ys, valid, n = waypoints_of(draw_tilted_line(heading, side * LANE_WIDTH))
        assert valid and n == 1
        true_y = np.tan(np.radians(heading)) * np.asarray(xs)
        assert np.asarray(ys) == pytest.approx(true_y, abs=0.03)

    def test_real_corner_line_keeps_half_lane_width(self):
        # 1210_1724 31.8 s: 왼쪽으로 도는 코너, 오른쪽 테이프 한 줄만 39° 기울어 보였다 (BEV 지면 점, 4개마다 1개)
        line = np.load(SAMPLES / '1210_1724' / 'lane_line_corner.npy').astype(float)
        params = LaneParams(**{**PARAMS.__dict__, 'lane_width_m': 1.17,
                               'waypoint_dists_m': [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5]})
        xs, ys, valid, n = waypoints_from_lines([line], params)
        assert valid and n == 1
        # 선을 직선(1차)으로 맞추므로 굽은 테이프의 먼 끝에서는 벌어진다. 가까운 절반만 본다.
        near = np.asarray(xs) <= line[:, 0].min() + 0.5 * np.ptp(line[:, 0])
        dist = [np.min(np.hypot(line[:, 0] - x, line[:, 1] - y)) for x, y in zip(xs[near], ys[near])]
        assert near.sum() >= 2
        # 예전(y 방향)은 0.585·cos 39° = 0.45 m 로 테이프에 붙었다
        assert np.asarray(dist) == pytest.approx(1.17 / 2.0, abs=0.05)


def with_side(side, **kw):
    return LaneParams(**{**PARAMS.__dict__, 'follow_side': side, **kw})


class TestFollowSide:
    """12/10 밤: course:=cw|ccw 면 바깥 선(CW 왼쪽, CCW 오른쪽)만 따라간다. 두 선 맞춤이 코너에서 틀렸다
    (1210_1915·1925 CCW 덕트 입구 AEB, CW 1916·1926 코너 조향 흔들림)."""

    def waypoints(self, img, side):
        p = with_side(side)
        return lane_waypoints(lane_mask(img, p), p)

    @pytest.mark.parametrize('side', ['left', 'right'])
    def test_consistent_pair_uses_the_center(self, side):
        # 직선 진동 대책: 두 선이 서로 맞으면 바깥 선이 아니라 가운데 (예전 bag 직선 75~93 % 가 두 선, 조향 흔들림 0.2°)
        img = draw_bev(offset=-0.1, heading_deg=8.0)
        both = self.waypoints(img, side)
        assert both[2] and both[3] == 2
        assert np.asarray(both[1]) == pytest.approx(np.asarray(waypoints_of(img)[1]), abs=1e-6)

    @pytest.mark.parametrize('side', ['left', 'right'])
    def test_inconsistent_pair_uses_the_chosen_line(self, side):
        # 두 선 간격이 차선 폭과 크게 다르다 (lane_width 0.8 인데 1.3) → 고른 쪽 선만
        img = np.full((HEIGHT, WIDTH, 3), FLOOR_BGR, dtype=np.uint8)
        alone_img = img.copy()
        for name, y in (('left', 0.65), ('right', -0.65)):
            ends = to_pixels(np.array([[0.3, y], [3.5, y]]))
            cv2.line(img, tuple(ends[0]), tuple(ends[1]), YELLOW_BGR, 5)
            if name == side:
                cv2.line(alone_img, tuple(ends[0]), tuple(ends[1]), YELLOW_BGR, 5)
        both = self.waypoints(img, side)
        alone = self.waypoints(alone_img, 'center')
        assert both[2] and both[3] == 2
        assert np.asarray(both[1]) == pytest.approx(np.asarray(alone[1]), abs=1e-6)

    def test_center_is_unchanged(self):
        img = draw_bev(offset=0.1)
        assert np.asarray(self.waypoints(img, 'center')[1]) == pytest.approx(np.asarray(waypoints_of(img)[1]))

    def test_falls_back_when_the_chosen_line_is_not_seen(self):
        img = draw_bev(right=False)                      # 오른쪽 선이 안 보인다
        xs, ys, valid, n = self.waypoints(img, 'right')
        assert valid and n == 1
        assert np.asarray(ys) == pytest.approx(np.asarray(waypoints_of(img)[1]))

    def test_unknown_side_is_an_error(self):
        with pytest.raises(ValueError):
            self.waypoints(draw_bev(), 'outer')

    def test_real_corner_line_with_a_piece_beside_it(self):
        # 1210_1724 31.8 s 실차 왼쪽 코너, 오른쪽(바깥) 테이프 한 줄. 1915 CCW 처럼 그 옆 0.4 m 에 다른 조각이
        # "두 번째 선" 으로 잡혀도 right 면 바깥 선만 써서 한 줄일 때와 같은 경로가 나온다. center 는 끌려간다
        line = np.load(SAMPLES / '1210_1724' / 'lane_line_corner.npy').astype(float)
        piece = line + [0.0, 0.4]
        kw = dict(lane_width_m=1.17, waypoint_dists_m=[1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5])
        assert not _pair_consistent([piece, line], with_side('right', **kw))   # 같은 쪽 → 안 맞는 쌍
        alone = waypoints_from_lines([line], with_side('center', **kw))
        picked = waypoints_from_lines(_pick_side([piece, line], with_side('right', **kw)), with_side('right', **kw))
        mixed = waypoints_from_lines([piece, line], with_side('center', **kw))
        assert np.asarray(picked[1]) == pytest.approx(np.asarray(alone[1]), abs=1e-6)
        assert np.max(np.abs(np.asarray(mixed[1]) - np.asarray(alone[1]))) > 0.2

    def test_corner_pieces_on_one_side_keep_the_boundary_line(self):
        # 1210_1724 9.50~9.66 s 연속 7프레임 (CCW, 왼쪽 코너 앞). 바깥(오른쪽) 테이프가 앞에서 꺾여 세로 조각과
        # 가로 조각이 따로 묶였다. 예전 "더 바깥 선" 규칙은 2·7번째 프레임에서 가로 조각(가까운 곳 y −1.35)을 골라
        # 조향이 1 ↔ 5° 로 튀었다. 경계 자리(−lane_width/2)에 가까운 세로 조각을 계속 골라야 한다.
        z = np.load(SAMPLES / '1210_1724' / 'lane_corner_pieces.npz')
        p = with_side('right', lane_width_m=1.17, waypoint_dists_m=[1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5])
        near_y, first_y = [], []
        for k in range(7):
            lines = [z[f'f{k}_{j}'].astype(float) for j in range(2)]
            assert not _pair_consistent(lines, p)
            use = _pick_side(lines, p)
            assert len(use) == 1
            f, lo = _line_func(use[0], p)
            near_y.append(float(f(lo)))
            first_y.append(waypoints_from_lines(use, p)[1][0])
        assert np.all(np.abs(np.asarray(near_y) + 1.17 / 2.0) < 0.15)
        assert np.max(np.abs(np.diff(first_y))) < 0.1


def _group_components_per_label(mask, params):
    """12/15 전 _group_components: 조각마다 labels == label 로 그림 전체를 훑는다. 결과 비교용."""
    from perception.core.camera import grid_to_ground
    bev = (params.bev_x_range_m, params.bev_y_range_m, params.bev_res_m)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    order = np.argsort(-stats[1:, cv2.CC_STAT_AREA]) + 1
    groups = []
    for label in order:
        rows, cols = np.nonzero(labels == label)
        pts = grid_to_ground(rows, cols, *bev)
        cx, cy = pts.mean(axis=0)
        best, best_dist = None, params.lane_width_m / 2.0
        for group in groups:
            dist = abs(np.polyval(group[1], cx) - cy)
            if dist < best_dist:
                best, best_dist = group, dist
        if best is None:
            groups.append([pts, _fit(pts[:, 0], pts[:, 1], 1)])
        else:
            best[0] = np.vstack([best[0], pts])
            best[1] = _fit(best[0][:, 0], best[0][:, 1], 1)
    lines = [g[0] for g in groups if len(g[0]) >= params.min_pixels]
    return sorted(lines, key=len, reverse=True)


def corner_mask_with_noise(n_noise, seed=0):
    """1210_1724 실제 코너 테이프(지면 점) + 오른쪽 직선 테이프 + 한 픽셀 잡음 n_noise 개."""
    line = np.load(SAMPLES / '1210_1724' / 'lane_line_corner.npy').astype(float)
    mask = np.zeros((HEIGHT, WIDTH), np.uint8)
    for u, v in to_pixels(line):
        cv2.circle(mask, (int(u), int(v)), 3, 255, -1)
    ends = to_pixels([[0.3, -0.6], [3.5, -0.6]])
    cv2.line(mask, tuple(ends[0]), tuple(ends[1]), 255, 5)
    rng = np.random.default_rng(seed)
    mask[rng.integers(0, HEIGHT, n_noise), rng.integers(0, WIDTH, n_noise)] = 255
    return mask


class TestGroupComponentsWithNoise:
    """12/15: 1215_2147 덕트 출구에서 /lane_state 가 3 초 동안 5 Hz (간격 최대 341 ms). 카메라는 40 Hz.
    조각마다 그림 전체를 훑어 시간이 잡음 조각 수에 비례했다 (개발 PC 909 조각 329 ms). 묶는 결과는 그대로여야 한다."""

    @pytest.mark.parametrize('n_noise', [0, 300, 3000])
    def test_same_lines_as_the_per_label_loop(self, n_noise):
        mask = corner_mask_with_noise(n_noise, seed=n_noise)
        new, old = _group_components(mask, PARAMS), _group_components_per_label(mask, PARAMS)
        assert len(new) == len(old) >= 2
        for a, b in zip(new, old):
            assert np.array_equal(a, b)

    def test_many_noise_blobs_stay_fast(self):
        import time
        mask = corner_mask_with_noise(1000)
        _group_components(mask, PARAMS)
        t = time.perf_counter()
        for _ in range(3):
            _group_components(mask, PARAMS)
        assert (time.perf_counter() - t) / 3 < 0.08   # 개발 PC 예전 0.31 s, 지금 0.02 s
