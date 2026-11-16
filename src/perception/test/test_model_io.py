"""waypoint 모델 입출력 변환 테스트."""
import numpy as np
import pytest

from perception.core.model_io import bev_to_input, output_to_waypoints

DISTS = [0.5, 1.0, 2.0]


def test_input_is_nchw_float_between_0_and_1():
    bev = np.zeros((380, 300, 3), dtype=np.uint8)
    bev[10, 20] = (255, 0, 51)   # B, G, R
    x = bev_to_input(bev)
    assert x.shape == (1, 3, 380, 300) and x.dtype == np.float32
    assert x[0, :, 10, 20] == pytest.approx([1.0, 0.0, 0.2])
    assert x.flags['C_CONTIGUOUS']


def test_output_is_split_into_x_and_y_in_meters():
    xs, ys, valid = output_to_waypoints([0.25, 0.01, 0.5, -0.02, 1.0, 0.1], DISTS, 2.0, 2.0)
    assert valid
    assert xs == pytest.approx([0.5, 1.0, 2.0])
    assert ys == pytest.approx([0.02, -0.04, 0.2])


@pytest.mark.parametrize('output', [
    [0.5, 0.0, 1.0, 0.0],                    # 개수가 다르다
    [0.5, 0.0, np.nan, 0.0, 2.0, 0.0],       # NaN
    [0.5, 0.0, -0.1, 0.0, 2.0, 0.0],         # 차 뒤
    [0.5, 0.0, 1.0, 0.0, 4.5, 0.0],          # 목표 거리의 2배보다 멀다
    [0.5, 1.2, 1.0, 0.0, 2.0, 0.0],          # 옆으로 너무 멀다
])
def test_implausible_output_is_invalid(output):
    assert not output_to_waypoints(output, DISTS, 1.0, 2.0)[2]
