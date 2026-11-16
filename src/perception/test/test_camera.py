"""카메라 기하 테스트. 부호와 축 방향이 docs/interfaces.md 의 약속과 맞는지 본다."""
import cv2
import numpy as np
import pytest

from perception.core.camera import (
    bev_maps, grid_matrix, grid_size, grid_to_ground, ground_homography, ground_to_grid,
    ground_to_image, horizon_row, image_to_ground, scale_intrinsics)

SIZE = (640, 400)
K = np.array([[348.0, 0.0, 322.0], [0.0, 347.0, 197.0], [0.0, 0.0, 1.0]])
NO_DISTORTION = np.zeros(5)
PITCH, HEIGHT, CAM_X = 6.0, 0.18, 0.25
X_RANGE, Y_RANGE, RES = [0.2, 4.0], [-1.5, 1.5], 0.01


def homography():
    return ground_homography(K, PITCH, HEIGHT, CAM_X)


def test_scale_intrinsics_matches_3x3_binning():
    full = np.array([[1044.0, 0.0, 966.0], [0.0, 1041.0, 591.0], [0.0, 0.0, 1.0]])
    assert scale_intrinsics(full, (1920, 1200), SIZE) == pytest.approx(K)


def test_point_straight_ahead_is_on_the_image_center_column():
    u, _ = ground_to_image([[1.0, 0.0]], homography())[0]
    assert u == pytest.approx(K[0, 2])


def test_left_of_the_car_is_left_in_the_image():
    u, _ = ground_to_image([[1.0, 0.3]], homography())[0]
    assert u < K[0, 2]


def test_farther_ground_is_higher_in_the_image():
    near, far = ground_to_image([[0.6, 0.0], [2.0, 0.0]], homography())
    assert far[1] < near[1]
    assert far[1] > horizon_row(K, PITCH)


def test_looking_down_moves_the_horizon_up():
    assert horizon_row(K, 10.0) < horizon_row(K, 0.0) == pytest.approx(K[1, 2])


def test_point_behind_the_camera_is_nan():
    assert np.all(np.isnan(ground_to_image([[CAM_X - 0.5, 0.0]], homography())))


def test_image_to_ground_inverts_ground_to_image():
    points = np.array([[0.6, 0.2], [1.5, -0.4], [2.0, 0.0]])
    pixels = ground_to_image(points, homography())
    assert image_to_ground(pixels, homography()) == pytest.approx(points)


def test_known_geometry_without_pitch():
    # pitch 0, 높이 h: 카메라에서 d 앞의 지면은 중심보다 fy·h/d 만큼 아래에 찍힌다.
    H = ground_homography(K, 0.0, 0.2, 0.0)
    _, v = ground_to_image([[1.0, 0.0]], H)[0]
    assert v == pytest.approx(K[1, 2] + K[1, 1] * 0.2 / 1.0)


def test_grid_size_is_width_height():
    assert grid_size(X_RANGE, Y_RANGE, RES) == (300, 380)


def test_grid_puts_forward_up_and_left_on_the_left():
    (u_left, v_far), (u_right, v_near) = ground_to_grid(
        [[3.0, 1.0], [1.0, -1.0]], X_RANGE, Y_RANGE, RES)
    assert u_left < u_right
    assert v_far < v_near


def test_grid_matrix_agrees_with_ground_to_grid():
    point = np.array([1.2, -0.3])
    u, v, w = grid_matrix(X_RANGE, Y_RANGE, RES) @ np.append(point, 1.0)
    assert [u / w, v / w] == pytest.approx(ground_to_grid(point, X_RANGE, Y_RANGE, RES)[0])


def test_grid_to_ground_returns_pixel_centers():
    x, y = grid_to_ground([0], [0], X_RANGE, Y_RANGE, RES)[0]
    assert (x, y) == pytest.approx((4.0 - 0.005, 1.5 - 0.005))


class TestBevMaps:

    def maps(self, D=NO_DISTORTION):
        return bev_maps(K, D, SIZE, PITCH, HEIGHT, CAM_X, X_RANGE, Y_RANGE, RES)

    def test_shape_is_the_bev_size(self):
        map_u, map_v = self.maps()
        assert map_u.shape == map_v.shape == (380, 300)
        assert map_u.dtype == np.float32

    def test_map_points_at_the_projected_pixel(self):
        map_u, map_v = self.maps()
        row, col = 250, 150
        ground = grid_to_ground([row], [col], X_RANGE, Y_RANGE, RES)
        expected = ground_to_image(ground, homography())[0]
        assert (map_u[row, col], map_v[row, col]) == pytest.approx(expected, abs=1e-2)

    def test_ground_the_camera_cannot_see_is_marked(self):
        map_u, _ = self.maps()
        assert map_u[-1, 0] == -1.0   # 코앞의 옆쪽: 화각 밖
        assert map_u[250, 150] >= 0.0

    def test_distortion_moves_the_pixel_but_not_the_visible_area(self):
        plain_u, _ = self.maps()
        barrel_u, _ = self.maps(D=np.array([-0.33, 0.11, 0.0, 0.0, -0.02]))
        assert np.array_equal(plain_u < 0, barrel_u < 0)
        assert barrel_u[150, 60] != pytest.approx(plain_u[150, 60], abs=0.5)

    def test_tape_on_the_ground_lands_where_it_is(self):
        # 지면 y = +0.4 m 에 놓인 테이프를 카메라 영상에 그리고 BEV로 편다.
        image = np.zeros((SIZE[1], SIZE[0]), dtype=np.uint8)
        ends = ground_to_image([[0.7, 0.4], [3.0, 0.4]], homography())
        cv2.line(image, tuple(int(round(c)) for c in ends[0]),
                 tuple(int(round(c)) for c in ends[1]), 255, 3)
        bev = cv2.remap(image, *self.maps(), cv2.INTER_LINEAR)
        rows, cols = np.nonzero(bev > 100)
        ground = grid_to_ground(rows, cols, X_RANGE, Y_RANGE, RES)
        assert np.median(ground[:, 1]) == pytest.approx(0.4, abs=0.03)
