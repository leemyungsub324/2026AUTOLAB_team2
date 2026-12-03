"""확인 화면 그리기 테스트. 점이 약속한 위치(x 전방 위쪽, y 왼쪽 +)에 찍히는지 본다."""
import numpy as np

from perception.core.viz import CLASSIC_BGR, MODEL_BGR, draw_lane_view, overlay_waypoints

GRID = ([0.2, 4.0], [-1.5, 1.5], 0.01)   # BEV 380 x 300, 1 cm/px


def blank_bev():
    return np.zeros((380, 300, 3), np.uint8)


def test_point_straight_ahead_is_on_the_center_column():
    bev = blank_bev()
    (u, v), = overlay_waypoints(bev, [1.5], [0.0], CLASSIC_BGR, GRID)
    assert u in (149, 150)                  # y = 0 은 가운데 열
    assert v in (249, 250)                  # x = 1.5 m → 위에서 2.5 m. 행 249 와 250 의 경계
    assert tuple(bev[v, u]) == CLASSIC_BGR


def test_left_waypoint_is_drawn_left_and_far_is_drawn_higher():
    bev = blank_bev()
    near_left, far_right = overlay_waypoints(bev, [1.0, 2.5], [0.3, -0.3], MODEL_BGR, GRID)
    assert near_left[0] < 150 < far_right[0]   # 왼쪽(y +)은 화면 왼쪽
    assert far_right[1] < near_left[1]         # 먼 점은 위쪽


def test_empty_waypoints_draw_nothing():
    bev = blank_bev()
    assert overlay_waypoints(bev, [], [], CLASSIC_BGR, GRID).shape == (0, 2)
    assert not bev.any()


def test_view_keeps_inputs_and_marks_mask_and_both_paths():
    raw = np.full((400, 640, 3), 40, np.uint8)
    bev = blank_bev()
    mask = np.zeros((380, 300), np.uint8)
    mask[300:, 40:50] = 255
    classic = (np.array([1.0, 1.5]), np.array([0.0, 0.0]))
    model = (np.array([1.0, 1.5]), np.array([0.5, 0.5]))
    out = draw_lane_view(raw, bev, mask, classic, model, [('LANE', False)], GRID)
    assert not bev.any() and raw.mean() == 40          # 입력은 그대로
    assert out.shape == (380, 480 + 300 + 330, 3)
    view = out[:, 480:780]
    assert (view[350, 45] > 0).any()                    # 마스크 칠함
    assert tuple(view[249, 149]) == CLASSIC_BGR or tuple(view[249, 150]) == CLASSIC_BGR
    assert tuple(view[249, 99]) == MODEL_BGR or tuple(view[249, 100]) == MODEL_BGR


def test_missing_camera_and_bev_still_make_a_frame():
    out = draw_lane_view(None, None, None, None, None, [('no data', True)], GRID)
    assert out.shape == (380, 480 + 300 + 330, 3)
    assert out.any()                                    # 경고 글자가 보인다
