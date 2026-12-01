"""관측 생성 테스트. observe 전체는 cluster_scan(라이다 담당)이 있어야 돌아간다."""
import numpy as np
import pytest

from mode_manager.core.observe import obstacle_alongside, observe
from mode_manager_test_params import make_params
from perception.core.scan_utils import Cluster
from perception.core.synth import beam_angles, box, corridor, raycast


def cluster(x, y, length):
    points = np.array([[x, y]])
    return Cluster(0, 0, points, length)


class TestObstacleAlongside:
    ARGS = dict(x_behind=-0.3, x_ahead=0.5, half_width=0.45, max_len=0.8)

    @pytest.mark.parametrize('x, y', [(0.0, 0.3), (0.3, -0.4), (-0.2, 0.4)])
    def test_short_cluster_next_to_the_car(self, x, y):
        assert obstacle_alongside([cluster(x, y, 0.3)], **self.ARGS)

    @pytest.mark.parametrize('x, y', [(1.0, 0.3), (-1.0, 0.3), (0.0, 1.5), (0.0, 0.65)])
    def test_outside_the_box(self, x, y):
        # (0.0, 0.65): 덕트 벽 조각. 측면 벽까지의 실측 거리(1201 bag 0.64~0.70 m)는 상자 밖이어야 한다.
        assert not obstacle_alongside([cluster(x, y, 0.3)], **self.ARGS)

    def test_long_cluster_is_a_wall(self):
        assert not obstacle_alongside([cluster(0.0, 0.5, 5.0)], **self.ARGS)

    def test_no_clusters(self):
        assert not obstacle_alongside([], **self.ARGS)


@pytest.mark.xfail(raises=NotImplementedError)
class TestObserve:
    """cluster_scan, find_obstacles 를 쓰는 통합 테스트."""

    def observe(self, segments, grid_alive=True):
        angles = beam_angles()
        return observe(raycast(angles, segments), angles, grid_alive, make_params())

    def test_empty_corridor(self):
        obs = self.observe(corridor(1.2))
        assert not obs.obstacle_ahead and not obs.obstacle_alongside

    def test_box_ahead(self):
        obs = self.observe(np.vstack([corridor(2.0), box(1.5, 0.0, 0.3, 0.3)]))
        assert obs.obstacle_ahead
        assert not obs.obstacle_alongside

    def test_box_alongside(self):
        obs = self.observe(np.vstack([corridor(2.0), box(0.0, 0.6, 0.3, 0.3)]))
        assert not obs.obstacle_ahead
        assert obs.obstacle_alongside

    def test_box_passed(self):
        obs = self.observe(np.vstack([corridor(2.0), box(-1.0, 0.6, 0.3, 0.3)]))
        assert not obs.obstacle_ahead
        assert not obs.obstacle_alongside

    def test_grid_alive_is_passed_through(self):
        assert not self.observe(corridor(1.2), grid_alive=False).grid_alive
