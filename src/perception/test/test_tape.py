"""테이프 점 (core/tape.py). 샘플은 11/24 bag 의 BEV (data/samples/1124_bev/)."""
import pathlib

import cv2
import numpy as np
import pytest
import yaml

from perception.core.tape import (TapeParams, blob_points, label_tape_blobs, tape_points,
                                  yellow_mask)

ROOT = pathlib.Path(__file__).parents[3]
SAMPLES = ROOT / 'data' / 'samples' / '1124_bev'
SAFE = yaml.safe_load((ROOT / 'src' / 'bringup' / 'config' / 'safe.yaml').read_text())
LANE = SAFE['lane_detector']['ros__parameters']
P = TapeParams(**{k: LANE[k] for k in TapeParams.__dataclass_fields__})
GEOM = (LANE['bev_x_range_m'], LANE['bev_y_range_m'], LANE['bev_res_m'])


def load(name):
    return cv2.imread(str(SAMPLES / name))


@pytest.mark.parametrize('name', ['bright_2058_000000.png', 'dark_2123_000000.png'])
def test_two_tapes_on_both_floors(name):
    points, ids = tape_points(load(name), *GEOM, P)
    assert len(np.unique(ids)) >= 2
    left, right = points[points[:, 1] > 0], points[points[:, 1] < 0]
    assert len(left) > 10 and len(right) > 10
    # 차는 차선 안에 있다. 두 테이프 사이 거리는 1 m 안팎 (실측 차선 폭 1.2 m, 카메라 값 오차 포함)
    gap = np.median(left[:, 1]) - np.median(right[:, 1])
    assert 0.7 < gap < 1.6


def test_glare_still_finds_a_tape():
    _, ids = tape_points(load('glare_2124_000000.png'), *GEOM, P)
    assert len(np.unique(ids)) >= 1


def test_no_tape_frame_gives_no_points():
    # 테이프가 없는 장면(흰 상자, 바닥 반사). HSV 범위에 걸리는 점 잡음은 면적으로 걸러진다.
    points, _ = tape_points(load('notape_2058_001028.png'), *GEOM, P)
    assert len(points) == 0


def test_points_are_in_front_of_the_car_inside_the_bev():
    points, _ = tape_points(load('bright_2058_000000.png'), *GEOM, P)
    x_range, y_range, _ = GEOM
    assert np.all((points[:, 0] >= x_range[0]) & (points[:, 0] <= x_range[1]))
    assert np.all((points[:, 1] >= y_range[0]) & (points[:, 1] <= y_range[1]))


def test_black_outside_the_camera_view_is_never_yellow():
    bev = np.zeros((380, 300, 3), np.uint8)
    assert yellow_mask(bev, P.tape_hsv_low, P.tape_hsv_high, 1).max() == 0


class TestStandingObjectFilter:
    """A형 안내판은 IPM에서 넓은 부채꼴로 번진다. 테이프 두께보다 훨씬 두껍다."""

    def scene(self):
        bev = load('bright_2058_000000.png').copy()
        sign = np.array([[150, 120], [120, 0], [230, 0], [190, 120]], np.int32)  # (u, v)
        cv2.fillPoly(bev, [sign], (0, 220, 240))  # BGR 노랑
        return bev

    def test_wide_sign_is_removed_but_tapes_stay(self):
        mask = yellow_mask(self.scene(), P.tape_hsv_low, P.tape_hsv_high, P.tape_open_px)
        raw = len(np.unique(cv2.connectedComponents(mask)[1])) - 1
        labels = label_tape_blobs(mask, P.tape_min_area_px, P.tape_max_width_m / GEOM[2])
        assert labels[60, 170] == 0                       # 안내판 자리
        assert len(np.unique(labels)) - 1 >= 2            # 테이프 두 줄은 남는다
        assert raw > len(np.unique(labels)) - 1

    def test_thin_long_line_is_kept(self):
        mask = np.zeros((380, 300), np.uint8)
        mask[50:350, 100:106] = 255
        assert label_tape_blobs(mask, 100, 25).max() > 0

    def test_small_speck_is_removed(self):
        mask = np.zeros((380, 300), np.uint8)
        mask[10:15, 10:15] = 255
        assert label_tape_blobs(mask, 100, 25).max() == 0


def test_points_are_thinned_to_the_step():
    labels = np.zeros((380, 300), np.int32)
    labels[100:200, 140:150] = 3     # 1 m × 0.1 m 덩어리
    points, ids = blob_points(labels, *GEOM, step_m=0.05)
    assert set(ids.tolist()) == {3}
    assert 20 <= len(points) <= 60   # 1 cm 픽셀 1000개 → 5 cm 간격 약 40개


def color_is_tape(hsv):
    """HSV 한 색으로 칠한 조각이 safe.yaml 의 테이프 범위에 드는지."""
    patch = cv2.cvtColor(np.full((10, 10, 3), hsv, dtype=np.uint8), cv2.COLOR_HSV2BGR)
    return bool(yellow_mask(patch, P.tape_hsv_low, P.tape_hsv_high, 1).mean() > 127)


@pytest.mark.parametrize('hsv', [
    (27, 114, 57),   # 12/1 어두운 바닥의 테이프 (예전 [18, 55, 90] 에서는 V 때문에 탈락)
    (26, 91, 55),
    (28, 150, 200),  # 밝은 곳의 테이프
])
def test_measured_tape_colors_pass(hsv):
    assert color_is_tape(hsv)


@pytest.mark.parametrize('hsv', [
    (14, 110, 150),  # 흰 바닥 위 덕트 테두리
    (21, 80, 55),    # 갈색 덕트 주름 (중앙값)
    (0, 0, 255),     # 포화된 흰 바닥
    (100, 20, 30),   # 어두운 바닥
    (28, 30, 120),   # 채도가 낮은 회색빛 반사
])
def test_measured_non_tape_colors_are_rejected(hsv):
    assert not color_is_tape(hsv)
