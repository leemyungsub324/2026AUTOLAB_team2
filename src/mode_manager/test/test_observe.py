"""관측 생성 테스트. observe 전체는 cluster_scan(라이다 담당)이 있어야 돌아간다."""
import numpy as np
import pytest

import pathlib

from mode_manager.core.observe import obstacle_alongside, observe, side_wall_visible, walls_ahead
from mode_manager_test_params import make_params
from perception.core.scan_utils import Cluster
from perception.core.synth import beam_angles, box, corridor, raycast, to_car_frame


def cluster(x, y, length):
    points = np.array([[x, y]])
    return Cluster(0, 0, points, length)


class TestSideWallVisible:
    ARGS = dict(window_deg=40.0, max_dist=1.5, min_ratio=0.5)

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

    def test_fov_without_side_beams(self):
        angles = np.radians(np.arange(-30.0, 30.0))
        assert not side_wall_visible(np.ones(angles.size), angles, 'left', **self.ARGS)


class TestObstacleAlongside:
    ARGS = dict(x_behind=-0.3, x_ahead=0.5, half_width=0.8, max_len=0.8)

    @pytest.mark.parametrize('x, y', [(0.0, 0.5), (0.3, -0.5), (-0.2, 0.7)])
    def test_short_cluster_next_to_the_car(self, x, y):
        assert obstacle_alongside([cluster(x, y, 0.3)], **self.ARGS)

    @pytest.mark.parametrize('x, y', [(1.0, 0.5), (-1.0, 0.5), (0.0, 1.5)])
    def test_outside_the_box(self, x, y):
        assert not obstacle_alongside([cluster(x, y, 0.3)], **self.ARGS)

    def test_long_cluster_is_a_wall(self):
        assert not obstacle_alongside([cluster(0.0, 0.5, 5.0)], **self.ARGS)

    def test_no_clusters(self):
        assert not obstacle_alongside([], **self.ARGS)



class TestWallsAhead:
    """덕트 입구 판정. autolab 트랙 오른쪽 통로 아래 끝: 덕트 끝 (3.85, -2.8), (5.25, -2.8) 에서 위로."""

    DUCTS = np.array([[3.85, -2.8, 3.90, -1.0], [5.25, -2.8, 5.30, -1.0]])
    ANGLES = beam_angles()

    def seen_from(self, x, y, yaw_deg):
        ranges = raycast(self.ANGLES, to_car_frame(self.DUCTS, x=x, y=y, yaw_deg=yaw_deg))
        return walls_ahead(ranges, self.ANGLES, 10.0, 90.0, 1.5)

    def test_duct_mouth_ahead(self):
        # 2026-12-02 시뮬: 차선을 잃은 자리. 두 덕트 끝이 앞 왼쪽·앞 오른쪽에 보인다
        assert self.seen_from(4.83, -3.44, 107.0)

    def test_facing_out_of_the_track(self):
        # RECOVER 뒤 동쪽(트랙 밖)을 본 자리. 앞 오른쪽이 비어 있다 → WALL 로 넘기지 않는다
        assert not self.seen_from(5.16, -3.33, 4.0)

    def test_far_from_the_ducts(self):
        assert not self.seen_from(4.55, -4.9, 90.0)

    def test_nan_is_ignored(self):
        assert not walls_ahead(np.full(self.ANGLES.size, np.nan), self.ANGLES, 10.0, 90.0, 1.5)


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
        obs = self.observe(np.vstack([corridor(2.0), box(0.0, 0.6, 0.3, 0.3)]))
        assert not obs.obstacle_ahead
        assert obs.obstacle_alongside

    def test_box_passed(self):
        obs = self.observe(np.vstack([corridor(2.0), box(-1.0, 0.6, 0.3, 0.3)]))
        assert not obs.obstacle_ahead
        assert not obs.obstacle_alongside

    def test_lane_valid_is_passed_through(self):
        assert self.observe(corridor(2.0), lane_valid=True).lane_valid


SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'


class TestNewObstacleMustBeAhead:
    """1210_1739: 덕트 입구 끝단이 차 바로 옆(통로 안 가장 가까운 점 0.2~0.7 m)에서 짧은 묶음으로 잡혀
    매 바퀴 GAP 을 0.5 초 켰다. 진짜 박스는 GAP 을 켤 때 0.84 m 보다 멀었다 (safe.yaml obstacle_min_x)."""

    def obs(self, name):
        ranges, angles = np.load(SAMPLES / '1210_1739' / name).T
        return observe(ranges, angles, False, make_params())

    def test_duct_mouth_edge_does_not_start_gap(self):
        o = self.obs('scan_duct_mouth_edge.npy')
        assert o.obstacle_ahead          # GAP 을 끝내는 판단에는 그대로 보인다
        assert o.obstacle_new is False   # 새로 GAP 을 켜지는 않는다

    def test_box_ahead_still_starts_gap(self):
        o = self.obs('scan_box_ahead.npy')
        assert o.obstacle_ahead and o.obstacle_new
