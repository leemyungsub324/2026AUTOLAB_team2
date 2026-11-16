"""고전 차선 검출 계약 테스트. (카메라 담당) 구현하면 xfail이 pass나 fail로 바뀐다.

BEV 그림을 지면 좌표로 직접 그려서 넣는다. 실제 트랙 이미지가 생기면 data/samples/ 의
이미지를 쓰는 테스트를 여기에 더한다.
"""
import cv2
import numpy as np
import pytest

from perception.core.camera import grid_size, ground_to_grid
from perception.core.lane import LaneParams, lane_mask, lane_waypoints

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

YELLOW_BGR = (0, 220, 240)  # HSV로 H≈29
FLOOR_BGR = (128, 128, 128)
LANE_WIDTH = 0.8
DISTS = [0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]
PARAMS = LaneParams(
    calib_file='', cam_height_m=0.18, cam_pitch_deg=6.0, cam_x_m=0.25,
    bev_x_range_m=[0.2, 4.0], bev_y_range_m=[-1.5, 1.5], bev_res_m=0.01,
    hsv_low=[20, 80, 80], hsv_high=[35, 255, 255], min_pixels=200,
    lane_width_m=LANE_WIDTH, waypoint_dists_m=DISTS)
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
