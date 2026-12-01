"""관측 생성 테스트. observe 전체는 cluster_scan(라이다 담당)이 있어야 돌아간다."""
import pathlib

import numpy as np
import pytest

from mode_manager.core.observe import obstacle_alongside, observe, side_wall_visible
from mode_manager_test_params import make_params
from perception.core.scan_utils import Cluster
from perception.core.synth import beam_angles, box, corridor, raycast, to_car_frame

SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'


def cluster(x, y, length):
    points = np.array([[x, y]])
    return Cluster(0, 0, points, length)


class TestSideWallVisible:
    ARGS = dict(window_deg=40.0, max_dist=1.5, min_ratio=0.5, min_valid_ratio=0.15)

    def visible(self, segments, side):
        angles = beam_angles()
        return side_wall_visible(raycast(angles, segments), angles, side, **self.ARGS)

    def test_corridor_has_both_walls(self):
        assert self.visible(corridor(2.0), 'left')
        assert self.visible(corridor(2.0), 'right')

    def test_open_space_has_no_walls(self):
        far = corridor(10.0)
        assert not self.visible(far, 'left')
        assert not self.visible(far, 'right')

    def test_only_the_near_side(self):
        segments = to_car_frame(corridor(4.0), y=1.5)  # 왼쪽 0.5 m, 오른쪽 3.5 m
        assert self.visible(segments, 'left')
        assert not self.visible(segments, 'right')

    def test_nan_only_means_no_wall(self):
        angles = beam_angles()
        ranges = np.full(angles.size, np.nan)
        assert not side_wall_visible(ranges, angles, 'left', **self.ARGS)

    def test_dropped_beams_do_not_hide_a_near_wall(self):
        # 검은 덕트: 빔 4개 중 3개가 NaN 이어도 남은 빔이 모두 가까우면 벽이다.
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.3))
        ranges[np.arange(ranges.size) % 4 != 0] = np.nan
        assert side_wall_visible(ranges, angles, 'left', **self.ARGS)
        assert side_wall_visible(ranges, angles, 'right', **self.ARGS)

    def test_too_few_valid_beams_means_no_decision(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.3))
        ranges[np.arange(ranges.size) % 20 != 0] = np.nan   # 유효 5% < 15%
        assert not side_wall_visible(ranges, angles, 'left', **self.ARGS)

    def test_real_duct_scan_from_lane_deadlock(self):
        # 1201_2023 44.5초: LANE 에서 차선을 잃고 덕트 통로에 갇혀 있던 스캔.
        # 오른쪽 벽은 유효 빔 24% 가 전부 0.7 m 안인데, 예전 규칙(전체 빔 대비 50%)은 벽 없음으로 봤다.
        ranges, angles = np.load(SAMPLES / '1201_2023' / 'scan_sparse_walls.npy').T.astype(float)
        assert side_wall_visible(ranges, angles, 'left', **self.ARGS)
        assert side_wall_visible(ranges, angles, 'right', **self.ARGS)
        old_rule = {**self.ARGS, 'min_valid_ratio': 0.0}
        with np.errstate(invalid='ignore'):
            window = np.abs(angles + np.pi / 2) <= np.radians(20.0)
            assert np.mean(ranges[window] <= 1.5) < old_rule['min_ratio']

    def test_fov_without_side_beams(self):
        angles = np.radians(np.arange(-30.0, 30.0))
        assert not side_wall_visible(np.ones(angles.size), angles, 'left', **self.ARGS)


class TestObstacleAlongside:
    ARGS = dict(x_behind=-0.3, x_ahead=0.5, half_width=0.45, max_len=0.8)

    @pytest.mark.parametrize('x, y', [(0.0, 0.3), (0.3, -0.4), (-0.2, 0.4)])
    def test_short_cluster_next_to_the_car(self, x, y):
        assert obstacle_alongside([cluster(x, y, 0.3)], **self.ARGS)

    @pytest.mark.parametrize('x, y', [(1.0, 0.3), (-1.0, 0.3), (0.0, 1.5), (0.0, 0.65)])
    def test_outside_the_box(self, x, y):
        # (0.0, 0.65): 덕트 벽 조각. 측면 벽까지의 실측 거리(0.64~0.70 m)는 상자 밖이어야 한다.
        assert not obstacle_alongside([cluster(x, y, 0.3)], **self.ARGS)

    def test_long_cluster_is_a_wall(self):
        assert not obstacle_alongside([cluster(0.0, 0.5, 5.0)], **self.ARGS)

    def test_no_clusters(self):
        assert not obstacle_alongside([], **self.ARGS)


@pytest.mark.xfail(raises=NotImplementedError)
class TestObserve:
    """cluster_scan, find_obstacles 를 쓰는 통합 테스트."""

    def observe(self, segments, lane_valid=False):
        angles = beam_angles()
        return observe(raycast(angles, segments), angles, lane_valid, make_params())

    def test_empty_corridor(self):
        obs = self.observe(corridor(2.0))
        assert obs.left_wall and obs.right_wall
        assert not obs.obstacle_ahead and not obs.obstacle_alongside

    def test_box_ahead(self):
        obs = self.observe(np.vstack([corridor(2.0), box(1.5, 0.0, 0.3, 0.3)]))
        assert obs.obstacle_ahead
        assert not obs.obstacle_alongside

    def test_box_alongside(self):
        obs = self.observe(np.vstack([corridor(2.0), box(0.0, 0.42, 0.2, 0.2)]))
        assert not obs.obstacle_ahead
        assert obs.obstacle_alongside

    def test_box_passed(self):
        obs = self.observe(np.vstack([corridor(2.0), box(-1.0, 0.6, 0.3, 0.3)]))
        assert not obs.obstacle_ahead
        assert not obs.obstacle_alongside

    def test_lane_valid_is_passed_through(self):
        assert self.observe(corridor(2.0), lane_valid=True).lane_valid
