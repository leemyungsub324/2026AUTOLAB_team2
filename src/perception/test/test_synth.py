"""테스트용 가짜 스캔 생성기 자체의 검증. 다른 테스트의 기준이므로 먼저 맞아야 한다."""
import numpy as np
import pytest

from perception.core.synth import beam_angles, box, corridor, raycast, to_car_frame


def value_at(ranges, angles, degrees):
    return ranges[np.argmin(np.abs(angles - np.radians(degrees)))]


def test_beam_angles_match_tea_resolution():
    angles = beam_angles(300.0, 0.24)
    assert np.degrees(angles[0]) == pytest.approx(-150.0)
    assert np.degrees(angles[-1]) == pytest.approx(150.0)
    assert np.degrees(angles[1] - angles[0]) == pytest.approx(0.24)


def test_corridor_distances_when_centered():
    angles = beam_angles()
    ranges = raycast(angles, corridor(2.0))
    assert value_at(ranges, angles, 90) == pytest.approx(1.0, abs=1e-3)
    assert value_at(ranges, angles, -90) == pytest.approx(1.0, abs=1e-3)


def test_left_is_positive_y():
    angles = beam_angles()
    ranges = raycast(angles, to_car_frame(corridor(2.0), y=0.5))
    assert value_at(ranges, angles, 90) == pytest.approx(0.5, abs=1e-3)
    assert value_at(ranges, angles, -90) == pytest.approx(1.5, abs=1e-3)


def test_positive_yaw_turns_car_counter_clockwise():
    # 차가 왼쪽으로 돌면 왼쪽 벽이 앞쪽으로 온다.
    angles = beam_angles()
    ranges = raycast(angles, to_car_frame(corridor(2.0), yaw_deg=30.0))
    assert value_at(ranges, angles, 60) == pytest.approx(1.0, abs=1e-2)


def test_box_blocks_the_beam_behind_it():
    angles = beam_angles()
    ranges = raycast(angles, np.vstack([corridor(2.0), box(1.5, 0.0, 0.4, 0.4)]))
    assert value_at(ranges, angles, 0) == pytest.approx(1.3, abs=1e-3)


def test_no_hit_is_nan():
    angles = beam_angles()
    assert np.isnan(raycast(angles, [[5.0, 1.0, 5.0, 2.0]])[np.argmin(np.abs(angles))])
