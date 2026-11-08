"""차선 검출 계약 테스트. (팀원 C) 구현하면 xfail이 pass나 fail로 바뀐다.

실제 트랙 이미지가 생기면 data/samples/ 의 이미지를 쓰는 테스트를 여기에 더한다.
"""
import cv2
import numpy as np
import pytest

from perception.core.lane import LaneParams, lane_error, lane_mask

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

HEIGHT, WIDTH = 400, 640
YELLOW_BGR = (0, 220, 240)  # HSV로 H≈29
PARAMS = LaneParams(
    hsv_low=[20, 80, 80], hsv_high=[35, 255, 255], mono_threshold=180, roi_top_ratio=0.5,
    min_pixels=200, lane_width_m=0.8, lane_width_px=400.0)


def draw_lane(center_x=320, lane_width=400, skew=0, left=True, right=True, mono=False):
    """바닥에 테이프 두 줄을 그린다. skew > 0 이면 위쪽이 오른쪽으로 기운다."""
    img = np.full((HEIGHT, WIDTH, 3), 40, dtype=np.uint8)
    half = lane_width // 2
    for present, x in ((left, center_x - half), (right, center_x + half)):
        if present:
            cv2.line(img, (x, HEIGHT - 1), (x + skew, HEIGHT // 2), YELLOW_BGR, 12)
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if mono else img


class TestLaneMask:

    def test_output_shape_and_values(self):
        mask = lane_mask(draw_lane(), PARAMS)
        assert mask.shape == (HEIGHT, WIDTH)
        assert mask.dtype == np.uint8
        assert set(np.unique(mask)) <= {0, 255}

    def test_finds_yellow_tape(self):
        assert lane_mask(draw_lane(), PARAMS)[HEIGHT - 10, 120] == 255

    def test_ignores_dark_floor(self):
        assert lane_mask(draw_lane(), PARAMS)[HEIGHT - 10, 320] == 0

    def test_ignores_white_on_color_camera(self):
        # 컬러 카메라에서는 바닥의 흰 반사를 테이프로 잡으면 안 된다.
        img = np.full((HEIGHT, WIDTH, 3), 255, dtype=np.uint8)
        assert lane_mask(img, PARAMS).sum() == 0

    def test_removes_area_above_roi(self):
        img = draw_lane()
        cv2.line(img, (0, 10), (WIDTH - 1, 10), YELLOW_BGR, 12)
        assert lane_mask(img, PARAMS)[10, 320] == 0

    def test_mono_camera_uses_brightness(self):
        img = np.full((HEIGHT, WIDTH), 40, dtype=np.uint8)
        img[HEIGHT - 50:, 100:112] = 220
        mask = lane_mask(img, PARAMS)
        assert mask.shape == (HEIGHT, WIDTH)
        assert mask[HEIGHT - 10, 105] == 255
        assert mask[HEIGHT - 10, 320] == 0


def error_of(img):
    return lane_error(lane_mask(img, PARAMS), PARAMS)


class TestLaneError:

    def test_centered_car_has_no_error(self):
        lateral, heading, valid, num_lines = error_of(draw_lane())
        assert valid
        assert num_lines == 2
        assert lateral == pytest.approx(0.0, abs=0.02)
        assert heading == pytest.approx(0.0, abs=0.05)

    def test_lane_center_on_the_right_means_car_is_left(self):
        lateral, _, valid, _ = error_of(draw_lane(center_x=370))
        assert valid
        assert lateral > 0.0

    def test_lane_center_on_the_left_means_car_is_right(self):
        lateral, _, valid, _ = error_of(draw_lane(center_x=270))
        assert valid
        assert lateral < 0.0

    def test_lateral_error_is_in_meters(self):
        # 50 px × (0.8 m / 400 px) = 0.1 m
        lateral, _, _, _ = error_of(draw_lane(center_x=370))
        assert lateral == pytest.approx(0.1, abs=0.03)

    def test_lane_leaning_right_means_car_turned_counter_clockwise(self):
        _, heading, valid, _ = error_of(draw_lane(skew=40))
        assert valid
        assert heading > 0.0

    def test_lane_leaning_left_means_car_turned_clockwise(self):
        _, heading, valid, _ = error_of(draw_lane(skew=-40))
        assert valid
        assert heading < 0.0

    def test_no_lines_is_invalid(self):
        lateral, heading, valid, num_lines = error_of(draw_lane(left=False, right=False))
        assert not valid
        assert num_lines == 0
        assert lateral == 0.0 and heading == 0.0

    def test_only_left_line_offsets_by_half_lane_width(self):
        # 왼쪽 선이 x=120이면 차선 중심은 120 + 200 = 320, 즉 화면 중앙이다.
        lateral, _, valid, num_lines = error_of(draw_lane(right=False))
        assert valid
        assert num_lines == 1
        assert lateral == pytest.approx(0.0, abs=0.03)

    def test_only_right_line_offsets_by_half_lane_width(self):
        lateral, _, valid, num_lines = error_of(draw_lane(left=False))
        assert valid
        assert num_lines == 1
        assert lateral == pytest.approx(0.0, abs=0.03)

    def test_mono_camera_gives_same_result(self):
        lateral, _, valid, num_lines = error_of(draw_lane(center_x=370, mono=True))
        assert valid
        assert num_lines == 2
        assert lateral > 0.0
