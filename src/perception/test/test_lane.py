"""고전 차선 검출 계약 테스트. (카메라 담당) 구현하면 xfail이 pass나 fail로 바뀐다.

BEV 그림을 지면 좌표로 직접 그려서 넣는다. 실제 트랙 이미지가 생기면 data/samples/ 의
이미지를 쓰는 테스트를 여기에 더한다.
"""
import cv2
import numpy as np
import pytest

from perception.core.camera import grid_size, ground_to_grid
import pathlib

from perception.core.lane import LaneParams, lane_mask, lane_waypoints, waypoints_from_lines

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

YELLOW_BGR = (0, 220, 240)  # HSV로 H≈29
FLOOR_BGR = (128, 128, 128)
LANE_WIDTH = 0.8
DISTS = [0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]
PARAMS = LaneParams(
    calib_file='', cam_height_m=0.18, cam_pitch_deg=6.0, cam_x_m=0.25,
    bev_x_range_m=[0.2, 4.0], bev_y_range_m=[-1.5, 1.5], bev_res_m=0.01,
    hsv_low=[20, 80, 80], hsv_high=[35, 255, 255], min_pixels=200,
    lane_width_m=LANE_WIDTH, waypoint_dists_m=DISTS, voxel_m=0.06, agree_tol_m=0.35, ambiguous_end_m=0.3)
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


def draw_polylines(polys, color=YELLOW_BGR):
    """지면 좌표 점열들을 테이프(5 px)로 그린 BEV."""
    img = np.full((HEIGHT, WIDTH, 3), FLOOR_BGR, dtype=np.uint8)
    for p in polys:
        cv2.polylines(img, [to_pixels(np.asarray(p, dtype=float)).reshape(-1, 1, 2)], False, color, 5)
    return img


def corner_tapes(vertex_x, turn_deg, length=3.0):
    """중심선이 x = vertex_x 에서 왼쪽으로 turn_deg 각지게 꺾이는 차선의 (안쪽, 바깥) 테이프. 사진(CCW 덕트 입구)처럼 꼭짓점이 각지다."""
    half = LANE_WIDTH / 2.0
    t = np.radians(turn_deg)
    d = np.array([np.cos(t), np.sin(t)])
    k = np.tan(t / 2.0) * half
    inner = [(0.0, half), (vertex_x - k, half), tuple(np.array([vertex_x - k, half]) + length * d)]
    outer = [(0.0, -half), (vertex_x + k, -half), tuple(np.array([vertex_x + k, -half]) + length * d)]
    return inner, outer


class TestSharpCornerAndCrossingTape:
    """12/10 밤: 테이프를 y = f(x) 가 아니라 끝에서 끝으로 이어진 점열로 맞춘다.
    CCW 덕트 입구는 직선 끝에서 왼쪽으로 각지게 꺾이고, 꺾인 바깥 테이프가 카메라 앞을 가로지른다.
    예전에는 그 장면에서 조향이 반대(−12°)로 나오거나 선을 못 찾았다 (1210_1915·1925 AEB)."""

    @pytest.mark.parametrize('turn', [90.0, 110.0])
    def test_corner_ahead_goes_straight_then_turns_left(self, turn):
        inner, outer = corner_tapes(1.2, turn)
        xs, ys, valid, _ = waypoints_of(draw_polylines([inner, outer]))
        assert valid
        assert ys[0] == pytest.approx(0.0, abs=0.08)            # 0.5 m: 아직 직선
        assert ys[-1] > 0.5                                       # 2.0 m: 꼭짓점을 돌아 왼쪽
        assert xs[-1] < 1.2 + 0.15                                # 꼭짓점 너머로 곧게 가지 않는다

    def test_only_the_crossing_part_of_the_outer_tape(self):
        # 꺾인 뒤 바깥 테이프만 차 앞을 가로지른다 (x ≈ 1.5). 중심선은 차 쪽으로 half 옮긴 x ≈ 1.1
        crossing = [(1.5, -0.4), (1.5, 1.4)]
        prior = (np.asarray(DISTS) * 0.0 + 1.0, np.linspace(-0.2, 1.0, len(DISTS)))   # 직전 경로: 왼쪽으로 가던 중
        lines = TestSharpCornerAndCrossingTape._lines(draw_polylines([crossing]))
        xs, ys, valid, n = waypoints_from_lines(lines, PARAMS, prior)
        assert valid and n == 1
        assert ys[0] == pytest.approx(0.0, abs=0.05) and xs[0] == pytest.approx(0.5, abs=0.05)  # 차에서 곧게
        assert xs[-1] == pytest.approx(1.5 - LANE_WIDTH / 2.0, abs=0.08)                       # 테이프 앞 half
        assert ys[-1] > 0.5                                                                      # 왼쪽으로

    def test_broken_curved_tape_stays_one_line(self):
        # 왼쪽으로 휘는 바깥 테이프가 중간에 끊겨 보인다 (그림자, 이음매). 예전에는 두 "선" 이 돼 조향이 풀렸다
        r = 1.0 + LANE_WIDTH / 2.0
        a = np.radians(np.linspace(-90.0, 0.0, 200))
        tape = np.column_stack([r * np.cos(a), 1.0 + r * np.sin(a)])
        ang = np.degrees(a)
        img = draw_polylines([tape[ang < -45.0], tape[ang > -37.0]])
        whole = waypoints_of(draw_polylines([tape]))
        xs, ys, valid, n = waypoints_of(img)
        assert valid and n == 1
        assert np.asarray(ys) == pytest.approx(whole[1], abs=0.05)

    def test_both_tapes_in_a_right_arc_point_right(self):
        # CW 1916·1926: 오른쪽 코너에서 두 선 프레임의 먼 점이 왼쪽(+0.6~+0.9 m)에 찍혀 조향이 프레임마다 흔들렸다
        r = 1.2
        a = np.radians(np.linspace(0.0, 120.0, 300))
        tapes = [np.column_stack([(r + s) * np.sin(a), -r + (r + s) * np.cos(a)]) for s in (LANE_WIDTH / 2, -LANE_WIDTH / 2)]
        xs, ys, valid, n = waypoints_of(draw_polylines(tapes))
        assert valid and n == 2
        true_y = -(r - np.sqrt(np.maximum(r ** 2 - np.asarray(xs) ** 2, 0.0)))
        assert np.all(np.diff(ys) < 0.0)                          # 갈수록 오른쪽
        assert np.asarray(ys)[:3] == pytest.approx(true_y[:3], abs=0.08)

    def test_real_corner_line_cut_in_two_is_still_one_line(self):
        # 1210_1724 31.8 s 실차 코너 테이프(오른쪽 한 줄)를 가운데에서 15 cm 끊는다
        line = np.load(SAMPLES / '1210_1724' / 'lane_line_corner.npy').astype(float)
        params = LaneParams(**{**PARAMS.__dict__, 'lane_width_m': 1.17,
                               'waypoint_dists_m': [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5]})
        order = np.argsort(line[:, 0])
        line = line[order]
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(line, axis=0).T))])
        mid = s[-1] / 2.0
        img = draw_polylines([line[s < mid - 0.075], line[s > mid + 0.075]])
        lines = TestSharpCornerAndCrossingTape._lines(img, params)
        assert len(lines) == 1
        cut = waypoints_from_lines(lines, params)
        whole = waypoints_from_lines(TestSharpCornerAndCrossingTape._lines(draw_polylines([line]), params), params)
        assert np.asarray(cut[1]) == pytest.approx(whole[1], abs=0.05)

    @staticmethod
    def _lines(img, params=PARAMS):
        from perception.core.lane import _group_components
        return _group_components(lane_mask(img, params), params)[:2]
