"""속도 프로파일 테스트. 실제 경로는 data/samples/1203_1554/slam_lap1_path.npy
(1203_1554 1바퀴째를 slam_toolbox 로 매핑한 궤적, 0.1 m 간격, 지도 좌표 m).
9 m 근처(18.6 s)에 AEB 뒤 후진해서 길을 되짚은 부분이 그대로 들어 있다."""
import pathlib

import numpy as np
import pytest

from mode_manager.core.speed_profile import (ProfileParams, build_profile, lap_time, limit_accel, path_curvature,
                                             project_s, remove_backtrack, resample_closed, speed_cap)

SAMPLE = pathlib.Path(__file__).parents[3] / 'data' / 'samples' / '1203_1554' / 'slam_lap1_path.npy'
P = ProfileParams(ds=0.1, smooth_m=1.0, v_max=4.0, v_min=0.8, a_lat=3.0, a_acc=2.5, a_brake=3.0)


def circle(r, n=400, ccw=True):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False) * (1 if ccw else -1)
    return np.stack([r * np.cos(t), r * np.sin(t)], 1)


@pytest.fixture(scope='module')
def track():
    return build_profile(np.load(SAMPLE), P)


class TestCurvature:
    @pytest.mark.parametrize('r', [1.0, 2.0])
    def test_circle_curvature_is_one_over_radius(self, r):
        pts = resample_closed(circle(r), 0.05)
        _, k = path_curvature(pts, 0.05, 0.3)
        assert np.median(k) == pytest.approx(1.0 / r, rel=0.05)

    def test_clockwise_is_negative(self):
        pts = resample_closed(circle(1.5, ccw=False), 0.05)
        _, k = path_curvature(pts, 0.05, 0.3)
        assert np.median(k) == pytest.approx(-1.0 / 1.5, rel=0.05)

    def test_track_turns_once_counterclockwise(self, track):
        # 1203_1554 는 반시계로 돈다: 곡률 적분 = 한 바퀴 +2π
        assert np.sum(track.kappa) * track.ds == pytest.approx(2 * np.pi, abs=0.3)


class TestBacktrack:
    def test_reverse_and_forward_again_is_removed(self):
        # 0 → 2 m 앞으로, 1 m 후진, 다시 3 m 까지 앞으로
        x = np.concatenate([np.arange(0, 2, 0.05), np.arange(2, 1, -0.05), np.arange(1, 3, 0.05)])
        out = remove_backtrack(np.stack([x, np.zeros_like(x)], 1), 0.05)
        assert np.all(np.diff(out[:, 0]) > 0)
        assert out[-1, 0] == pytest.approx(2.95)

    def test_sample_has_no_cusp_after_cleaning(self, track):
        # 후진 구간이 남으면 곡률이 수십 1/m 로 튄다. 이 차의 최소 회전 반경은 약 0.55 m (조향 25°)
        assert np.abs(track.kappa).max() < 1 / 0.4


class TestProfile:
    def test_circle_speed_is_lateral_limit(self):
        prof = build_profile(circle(1.5), P)
        assert np.median(prof.v) == pytest.approx(np.sqrt(P.a_lat * 1.5), rel=0.05)

    def test_accel_and_brake_limits(self, track):
        v, ds = track.v, track.ds
        dv2 = np.roll(v, -1) ** 2 - v ** 2
        assert np.all(dv2 <= 2 * P.a_acc * ds + 1e-6)
        assert np.all(-dv2 <= 2 * P.a_brake * ds + 1e-6)

    def test_limit_accel_closes_the_loop(self):
        # 끝이 느리면 처음도 그만큼만 빨라야 한다 (닫힌 경로)
        v = np.full(100, 5.0)
        v[-1] = 1.0
        out = limit_accel(v, 0.1, 2.0, 2.0)
        assert out[0] <= np.sqrt(1.0 + 2 * 2.0 * 0.1) + 1e-9

    def test_bounds(self, track):
        assert track.v.min() >= P.v_min - 1e-9
        assert track.v.max() <= P.v_max + 1e-9

    def test_corners_slower_than_straights(self, track):
        k = np.abs(track.kappa)
        assert track.v[k > np.percentile(k, 90)].mean() < track.v[k < np.percentile(k, 30)].mean()

    def test_lap_time_between_bounds(self, track):
        t = lap_time(track)
        assert track.length / P.v_max < t < track.length / P.v_min
        assert 24.0 < track.length < 28.0      # 1203_1554 한 바퀴: SLAM 지도 기준 약 26 m (후진 구간 제외)


class TestRuntime:
    def test_project_finds_own_point(self, track):
        i = 123
        x, y = track.xy[i]
        assert project_s(track, x, y) == pytest.approx(i * track.ds)

    def test_window_keeps_progress_on_parallel_corridor(self, track):
        # 경로 위의 어느 점과, 경로상 멀리(>5 m) 떨어졌지만 거리상 가장 가까운 점을 고른다 (덕트 섬 반대편 등).
        n = len(track.v)
        i = 50
        far = (i + np.arange(int(5 / track.ds), n - int(5 / track.ds))) % n
        j = far[np.argmin(np.hypot(*(track.xy[far] - track.xy[i]).T))]
        mid = (track.xy[i] + track.xy[j]) / 2 + (track.xy[i] - track.xy[j]) * 0.1   # i 쪽으로 조금 치우친 점
        s = project_s(track, *mid, s_prev=i * track.ds, window_m=1.5)
        assert abs(s - i * track.ds) <= 1.5 + 1e-9

    def test_speed_cap_preview_is_conservative(self, track):
        for s in np.arange(0, track.length, 0.7):
            i = int(np.floor(s / track.ds))
            assert speed_cap(track, s, 0.8) <= track.v[i] + 1e-9
            assert speed_cap(track, s, 0.0) == pytest.approx(track.v[i])

    def test_speed_cap_wraps_around(self, track):
        assert np.isfinite(speed_cap(track, track.length - 0.05, 1.0))
