from dataclasses import replace

import cv2
import numpy as np

from label_geometry.lane import LaneParams, lane_mask, lane_waypoints


def params():
    return LaneParams(calib_file='unused', cam_height_m=.221, cam_pitch_deg=6.45,
                      cam_x_m=.236, bev_x_range_m=[.2, 4.], bev_y_range_m=[-1.5, 1.5],
                      bev_res_m=.01, hsv_low=[15, 60, 60], hsv_high=[40, 255, 255],
                      min_pixels=30, lane_width_m=1.25,
                      waypoint_dists_m=[1., 1.25, 1.5, 1.75, 2., 2.25, 2.5])


def test_two_yellow_tapes_produce_central_forward_path():
    image = np.zeros((380, 300, 3), np.uint8)
    for u in [88, 212]:
        cv2.line(image, (u, 20), (u, 350), (0, 255, 255), 3)
    p = params()
    x, y, valid, count = lane_waypoints(lane_mask(image, p), p)
    assert valid and count == 2 and len(x) == 7
    assert np.all(np.diff(x) > 0)
    np.testing.assert_allclose(y, 0, atol=.03)
    np.testing.assert_allclose(x, p.waypoint_dists_m, atol=.03)


def test_single_tape_uses_half_width_to_infer_centre():
    mask = np.zeros((380, 300), np.uint8)
    cv2.line(mask, (88, 20), (88, 350), 255, 3)
    x, y, valid, count = lane_waypoints(mask, params())
    assert valid and count == 1 and len(x) == 7
    np.testing.assert_allclose(y, 0, atol=.03)


def test_short_observed_tape_does_not_create_far_targets():
    mask = np.zeros((380, 300), np.uint8)
    cv2.line(mask, (88, 260), (88, 350), 255, 3)
    p = params()
    x, y, valid, _ = lane_waypoints(mask, p)
    assert not valid and len(x) == len(y) == 0
    x, y, valid, count = lane_waypoints(mask, replace(p, waypoint_dists_m=[1.]))
    assert valid and count == 1 and len(x) == 1
