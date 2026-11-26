"""글로벌 경로 추종 (core/track.py). 경로는 합성 원(반지름 2 m). pure_pursuit 는 카메라 담당 stub 이라 대신 넣는다."""
from unittest import mock

import numpy as np
import pytest

from control.core import track
from control.core.track import (TrackParams, ahead_slice, camera_deviation, lateral_error,
                                lookahead, nearest_index, path_blocked, sector_scale,
                                target_speed, to_car, track_command, within)

N = 126
T = np.linspace(0, 2 * np.pi, N, endpoint=False)
CIRCLE = np.column_stack([2.0 * np.cos(T), 2.0 * np.sin(T)])     # 반시계
S = T * 2.0
TOTAL = 4 * np.pi


def params(**kw):
    base = dict(map_frame='map', base_frame='base_link', odom_topic='/odom', control_rate_hz=40.0, wheelbase=0.25,
                max_steer_deg=20.0, lookahead_time_s=1.0, lookahead_min_m=0.8, lookahead_max_m=1.5,
                search_window=20, speed_scale=1.0, sector_starts_m=[0.0, 5.0],
                sector_scales=[1.0, 0.5], min_speed=0.3, blocked_half_width_m=0.2,
                blocked_ahead_m=2.0, lane_timeout_s=0.2)
    base.update(kw)
    return TrackParams(**base)


def test_to_car_frame():
    assert to_car([[1.0, 1.0]], (1.0, 0.0, np.pi / 2)).ravel() == pytest.approx([1.0, 0.0])


class TestNearest:

    def test_global_search(self):
        assert nearest_index(CIRCLE, (0.0, 2.1), None, 10) == N // 4

    def test_window_keeps_the_hint_side(self):
        # 경로가 가까이 겹쳐도 지난번 점 근처만 본다.
        assert nearest_index(CIRCLE, (0.0, -2.0), hint=N // 4, window=5) in range(N // 4 - 5, N // 4 + 6)

    def test_wraps_around_the_loop(self):
        assert nearest_index(CIRCLE, CIRCLE[N - 1], hint=1, window=3) == N - 1


def test_lateral_error_sign():
    # 반시계 원 위 (2, 0) 에서 접선은 +y. 왼쪽은 원 안쪽(−x).
    assert lateral_error(CIRCLE, 0, (1.8, 0.0)) == pytest.approx(0.2, abs=1e-3)
    assert lateral_error(CIRCLE, 0, (2.3, 0.0)) == pytest.approx(-0.3, abs=1e-3)


def test_lookahead_follows_speed_within_limits():
    p = params()
    assert lookahead(0.0, p) == 0.8 and lookahead(1.2, p) == 1.2 and lookahead(3.0, p) == 1.5


def test_ahead_slice_wraps():
    idx = ahead_slice(N, N - 2, S, 0.3, TOTAL)
    assert list(idx[:3]) == [N - 2, N - 1, 0]


class TestSpeed:

    def test_sector_scale(self):
        assert sector_scale(1.0, [0.0, 5.0], [1.0, 0.5]) == 1.0
        assert sector_scale(6.0, [0.0, 5.0], [1.0, 0.5]) == 0.5

    def test_target_speed_and_floor(self):
        p = params(speed_scale=0.8)
        assert target_speed(2.0, 1.0, p) == pytest.approx(1.6)
        assert target_speed(2.0, 6.0, p) == pytest.approx(0.8)
        assert target_speed(0.1, 1.0, p) == 0.3


class TestBlockedAndCamera:

    def test_point_on_the_path_blocks(self):
        path = np.column_stack([np.linspace(0.1, 2.0, 20), np.zeros(20)])
        assert path_blocked(np.array([[1.0, 0.1]]), path, 0.2)
        assert not path_blocked(np.array([[1.0, 0.6]]), path, 0.2)    # 1.2 m 트랙의 벽
        assert not path_blocked(np.empty((0, 2)), path, 0.2)

    def test_within(self):
        pts = np.array([[-0.5, 0.0], [0.5, 0.0], [3.0, 0.0]])
        assert within(pts, 2.0).tolist() == [[0.5, 0.0]]

    def test_camera_deviation(self):
        path = np.column_stack([np.linspace(0.0, 3.0, 31), np.zeros(31)])
        assert camera_deviation([1.0, 2.0], [0.1, 0.3], path) == pytest.approx(0.3)
        assert np.isnan(camera_deviation([], [], path))


class TestTrackCommand:

    def test_passes_points_ahead_in_car_frame_to_pure_pursuit(self):
        p = params()
        pose = (2.0, 0.0, np.pi / 2)            # 원 위, 반시계 방향을 본다
        with mock.patch.object(track, 'pure_pursuit', return_value=0.1) as pp:
            out = track_command(CIRCLE, S, TOTAL, np.full(N, 1.0), pose, 1.0, None, p)
        xs, ys, look = pp.call_args.args[:3]
        assert np.all(xs > 0) and np.all(ys > -1e-9)    # 앞쪽, 왼쪽으로 굽는다
        assert look == pytest.approx(1.0)
        assert out['steer'] == 0.1 and out['index'] == 0 and out['speed'] == pytest.approx(1.0)
        assert out['lateral_error'] == pytest.approx(0.0, abs=1e-3)

    @pytest.mark.xfail(raises=NotImplementedError, reason='pure_pursuit: 카메라 담당')
    def test_real_pure_pursuit_turns_left_on_a_left_curve(self):
        out = track_command(CIRCLE, S, TOTAL, np.full(N, 1.0), (2.0, 0.0, np.pi / 2), 1.0, None, params())
        assert out['steer'] > 0
