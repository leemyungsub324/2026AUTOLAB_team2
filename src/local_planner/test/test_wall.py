"""Wall planner 계약 테스트. (라이다 담당) 구현하면 xfail이 pass나 fail로 바뀐다.

마지막 TestFollowWalls는 계획(plan_walls)과 추종(control 의 track, PID)을 이어서 본다. Lab 3 채점 기준과 같은 상황이다: 직선 통로에서 한쪽 벽에 가까울 때와
한쪽 벽을 향해 돌아 있을 때, 어느 쪽이든 올바른 방향으로 꺾어야 한다.
"""
import pathlib

import numpy as np
import pytest

from control.core.tracking import PID, TrackParams, track
from local_planner.core.wall import (WallParams, center_error, corridor_heading, plan_walls,
                                    wall_distance)
from perception.core.synth import beam_angles, corridor, raycast, to_car_frame

pytestmark = pytest.mark.xfail(raises=NotImplementedError)

THETA = 50.0
WINDOW = 3.0
MAX_DIST = 1.8
WIDTH = 2.0
LIDAR_X = 0.27
PARAMS = WallParams(
    theta_deg=THETA, lookahead=0.5, beam_window_deg=WINDOW, max_wall_dist=MAX_DIST, half_width=1.0,
    corner_front_dist=2.0, lidar_x=LIDAR_X, heading_gain=1.0, max_heading_deg=45.0)
# safe.yaml 의 wall_follow 와 같은 값. steer_mode 는 테스트마다 pursuit, pid 둘 다 본다.
TRACK = TrackParams(
    steer_mode='pursuit', max_steer_deg=20.0, wheelbase=0.323, lookahead_max=1.3,
    kp=1.0, ki=0.0, kd=0.1, i_limit=0.2, min_speed=0.4, max_speed=1.0, slow_dist=0.8, fast_dist=2.5,
    steer_breaks_deg=[10.0, 20.0], speeds=[1.0, 0.7, 0.4], lost_speed=0.4)


@pytest.fixture(params=['pursuit', 'pid'])
def follow_walls(request):
    """계획 → 추종. 노드 두 개(wall_planner → wall_follow)를 이은 것과 같다."""
    track_params = TrackParams(**{**TRACK.__dict__, 'steer_mode': request.param})

    def run(ranges, angles, pid, dt):
        return track(*plan_walls(ranges, angles, PARAMS), pid, dt, track_params)
    return run


def scan(y=0.0, yaw_deg=0.0):
    angles = beam_angles()
    return raycast(angles, to_car_frame(corridor(WIDTH), y=y, yaw_deg=yaw_deg)), angles


class TestWallDistance:

    @pytest.mark.parametrize('side', ['left', 'right'])
    def test_parallel_and_centered(self, side):
        dist, alpha = wall_distance(*scan(), side, THETA, 0.0, WINDOW, MAX_DIST)
        assert dist == pytest.approx(1.0, abs=0.01)
        assert alpha == pytest.approx(0.0, abs=0.01)

    def test_distance_changes_with_position(self):
        ranges, angles = scan(y=0.4)  # 왼쪽으로 치우침
        assert wall_distance(ranges, angles, 'left', THETA, 0.0, WINDOW, MAX_DIST)[0] == pytest.approx(0.6, abs=0.01)
        assert wall_distance(ranges, angles, 'right', THETA, 0.0, WINDOW, MAX_DIST)[0] == pytest.approx(1.4, abs=0.01)

    def test_alpha_is_negative_toward_the_wall(self):
        ranges, angles = scan(yaw_deg=10.0)  # 왼쪽 벽을 향해 돌아 있음
        _, alpha_left = wall_distance(ranges, angles, 'left', THETA, 0.0, WINDOW, MAX_DIST)
        _, alpha_right = wall_distance(ranges, angles, 'right', THETA, 0.0, WINDOW, MAX_DIST)
        assert alpha_left == pytest.approx(np.radians(-10.0), abs=0.01)
        assert alpha_right == pytest.approx(np.radians(10.0), abs=0.01)

    def test_perpendicular_distance_ignores_yaw(self):
        # D(t) = b·cosα 는 돌아 있어도 벽까지의 수직 거리다.
        dist, _ = wall_distance(*scan(yaw_deg=10.0), 'left', THETA, 0.0, WINDOW, MAX_DIST)
        assert dist == pytest.approx(1.0, abs=0.01)

    def test_lookahead_projects_into_the_future(self):
        # D(t+1) = 1.0 + 0.5·sin(-10°)
        dist, _ = wall_distance(*scan(yaw_deg=10.0), 'left', THETA, 0.5, WINDOW, MAX_DIST)
        assert dist == pytest.approx(1.0 + 0.5 * np.sin(np.radians(-10.0)), abs=0.01)

    def test_missing_wall_is_nan(self):
        angles = beam_angles()
        ranges = raycast(angles, [[-30.0, -1.0, 30.0, -1.0]])  # 오른쪽 벽만 있음
        dist, alpha = wall_distance(ranges, angles, 'left', THETA, 0.5, WINDOW, MAX_DIST)
        assert np.isnan(dist) and np.isnan(alpha)
        assert not np.isnan(wall_distance(ranges, angles, 'right', THETA, 0.5, WINDOW, MAX_DIST)[0])

    def test_far_wall_is_missing(self):
        # 파이프가 끝나면 NaN이 아니라 멀리 있는 교실 벽이 잡힌다.
        angles = beam_angles()
        ranges = raycast(angles, [[-30.0, 6.0, 30.0, 6.0]])
        dist, alpha = wall_distance(ranges, angles, 'left', THETA, 0.5, WINDOW, MAX_DIST)
        assert np.isnan(dist) and np.isnan(alpha)

    def test_far_side_beam_with_near_front_wall_is_missing(self):
        # 코너: 옆 빔 b는 멀리 보고 앞쪽 빔 a는 앞 벽에 맞는다. 계산하면 짧은 거리가 나온다.
        angles = beam_angles()
        segments = [
            [1.0, -5.0, 1.0, 5.0],     # 앞 벽. 빔 a(왼쪽 40°)는 약 1.3 m에서 맞는다.
            [-30.0, 8.0, 30.0, 8.0],   # 왼쪽 멀리 있는 벽. 빔 b는 8 m에서 맞는다.
        ]
        dist, alpha = wall_distance(
            raycast(angles, segments), angles, 'left', THETA, 0.5, WINDOW, MAX_DIST)
        assert np.isnan(dist) and np.isnan(alpha)

    def test_single_dropout_does_not_lose_the_wall(self):
        ranges, angles = scan()
        ranges[np.argmin(np.abs(angles - np.pi / 2))] = np.nan  # 빔 b
        dist, _ = wall_distance(ranges, angles, 'left', THETA, 0.0, WINDOW, MAX_DIST)
        assert dist == pytest.approx(1.0, abs=0.02)

    def test_does_not_assume_beam_index(self):
        # 시야각이 달라져도(Hokuyo 270°, TEA 300°) 결과가 같아야 한다.
        for fov in (270.0, 300.0):
            angles = beam_angles(fov, 0.25)
            ranges = raycast(angles, corridor(WIDTH))
            dist, _ = wall_distance(ranges, angles, 'left', THETA, 0.0, WINDOW, MAX_DIST)
            assert dist == pytest.approx(1.0, abs=0.01)


class TestCenterError:

    def test_both_walls(self):
        assert center_error(1.5, 0.5, 1.0) == pytest.approx(0.5)

    def test_positive_when_car_is_right_of_center(self):
        assert center_error(1.4, 0.6, 1.0) > 0.0

    def test_only_left_wall(self):
        assert center_error(1.5, np.nan, 1.0) == pytest.approx(0.5)

    def test_only_right_wall(self):
        assert center_error(np.nan, 1.5, 1.0) == pytest.approx(-0.5)

    def test_one_wall_matches_two_walls_at_full_width(self):
        # 벽이 하나 사라지는 순간 오차가 튀면 안 된다.
        both = center_error(1.3, 0.7, 1.0)
        assert center_error(1.3, np.nan, 1.0) == pytest.approx(both)
        assert center_error(np.nan, 0.7, 1.0) == pytest.approx(both)

    def test_no_walls_is_nan(self):
        assert np.isnan(center_error(np.nan, np.nan, 1.0))


class TestPlanWalls:
    """계획 결과 자체의 약속: 중앙선 위 목표점, 코너는 옆 점, 벽이 없으면 valid=False."""

    def test_target_is_on_the_centerline(self):
        valid, xs, ys, _ = plan_walls(*scan(y=-0.3), PARAMS)  # 오른쪽으로 치우침 → 중앙선은 왼쪽
        assert valid
        assert xs[0] == pytest.approx(LIDAR_X + PARAMS.lookahead)
        assert ys[0] == pytest.approx(0.3, abs=0.02)

    def test_corner_target_is_beside_the_axle(self):
        segments = [[-5.0, -1.0, 1.5, -1.0], [1.5, -1.0, 1.5, 6.0], [-5.0, 1.0, -1.0, 1.0]]
        angles = beam_angles()
        valid, xs, ys, clearance = plan_walls(raycast(angles, segments), angles, PARAMS)
        assert valid and xs[0] == 0.0 and ys[0] > 0.0
        assert clearance == pytest.approx(1.5, abs=0.01)

    def test_no_walls_is_invalid(self):
        angles = beam_angles()
        valid, xs, _, clearance = plan_walls(np.full(angles.size, np.nan), angles, PARAMS)
        assert not valid and xs.size == 0 and clearance == np.inf


OLD_STYLE = WallParams(**{**PARAMS.__dict__, 'heading_gain': 0.0})
SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples' / 'sim_autolab'


def bend_left(deg, at, width):
    """x = at 까지 곧다가 왼쪽으로 deg 만큼 꺾이는 통로 (차는 원점, 가운데).

    빔 a(옆에서 θ=50° 앞쪽)는 벽에 x = (width/2)/tan(40°) 쯤에서 닿는다. 꺾임이 그보다 가까워야 a 가 본다.
    """
    h, t = width / 2.0, np.radians(deg)
    d = np.array([np.cos(t), np.sin(t)])
    segs = []
    for side in (1, -1):
        joint = np.array([at, side * h])
        end = joint + 6.0 * d
        segs += [[-6.0, side * h, joint[0], joint[1]], [joint[0], joint[1], end[0], end[1]]]
    return np.array(segs)


class TestCorridorHeading:
    """통로 방향 ψ: 왼쪽 +. 꺾임 앞에서 목표점을 미리 돌리는 데 쓴다."""

    @pytest.mark.parametrize('yaw', [-15.0, 15.0])
    def test_turned_car_sees_the_corridor_turned_the_other_way(self, yaw):
        ranges, angles = scan(yaw_deg=yaw)
        _, a_left = wall_distance(ranges, angles, 'left', THETA, 0.5, WINDOW, MAX_DIST)
        _, a_right = wall_distance(ranges, angles, 'right', THETA, 0.5, WINDOW, MAX_DIST)
        assert np.degrees(corridor_heading(a_left, a_right)) == pytest.approx(-yaw, abs=1.0)

    def test_one_wall_is_enough(self):
        assert corridor_heading(0.2, np.nan) == pytest.approx(0.2)
        assert corridor_heading(np.nan, 0.2) == pytest.approx(-0.2)

    def test_no_walls_is_nan(self):
        assert np.isnan(corridor_heading(np.nan, np.nan))


class TestPlanWallsHeading:

    def test_straight_corridor_target_is_unchanged(self):
        for p in (PARAMS, OLD_STYLE):
            valid, xs, ys, _ = plan_walls(*scan(y=-0.3), p)
            assert valid and xs[0] == pytest.approx(LIDAR_X + p.lookahead)
            assert ys[0] == pytest.approx(0.3, abs=0.02)

    def test_turned_car_target_points_back_along_the_corridor(self):
        # 차가 통로에서 왼쪽으로 15° 돌아 있다 → 통로는 차 기준 오른쪽(−15°)
        valid, xs, ys, _ = plan_walls(*scan(yaw_deg=15.0), PARAMS)
        reach = LIDAR_X + PARAMS.lookahead
        assert valid
        assert np.degrees(np.arctan2(ys[0], xs[0])) == pytest.approx(-15.0, abs=2.0)
        assert np.hypot(xs[0], ys[0]) == pytest.approx(reach, abs=0.05)

    def test_bend_ahead_moves_the_target_toward_it(self):
        # 25° 완만한 꺾임. 더 급하면 왼쪽 빔 a 가 꺾임 너머로 빠져 코너 판단(옆 목표점)이 먼저 걸린다.
        angles = beam_angles()
        ranges = raycast(angles, bend_left(25.0, at=0.3, width=1.2))
        p = WallParams(**{**PARAMS.__dict__, 'half_width': 0.6, 'max_wall_dist': 1.5})
        old = WallParams(**{**p.__dict__, 'heading_gain': 0.0})
        _, _, y_new, _ = plan_walls(ranges, angles, p)
        _, _, y_old, _ = plan_walls(ranges, angles, old)
        assert y_old[0] > 0.0                 # 예전 방식도 왼쪽이긴 하다
        assert y_new[0] > y_old[0] + 0.05     # 통로 방향을 쓰면 더 일찍, 더 많이

    def test_heading_is_clipped(self):
        p = WallParams(**{**PARAMS.__dict__, 'max_heading_deg': 5.0})
        valid, xs, ys, _ = plan_walls(*scan(yaw_deg=15.0), p)
        assert np.degrees(np.arctan2(ys[0], xs[0])) == pytest.approx(-5.0, abs=1.0)

    def test_autolab_kink_turns_left_early(self):
        """2026-12-02 autolab 시뮬, (5.19, 0.46) 73°. 꺾임 0.9 m 앞.

        예전 방식은 목표점이 거의 정면(조향 약 3°)이라 그대로 바깥 덕트에 붙어 AEB 로 섰다.
        """
        ranges, angles = np.load(SAMPLES / 'scan_kink_approach.npy').T.astype(float)
        p = WallParams(**{**PARAMS.__dict__, 'half_width': 0.6, 'max_wall_dist': 1.5})
        old = WallParams(**{**p.__dict__, 'heading_gain': 0.0})

        def steer(params):
            valid, xs, ys, _ = plan_walls(ranges, angles, params)
            assert valid
            return np.degrees(np.arctan(TRACK.wheelbase * 2.0 * ys[0] / (xs[0] ** 2 + ys[0] ** 2)))

        assert steer(old) < 5.0
        assert steer(p) > 8.0


class TestFollowWalls:
    """Lab 3 채점 기준의 네 가지 상황."""

    @staticmethod
    def steer(follow_walls, y=0.0, yaw_deg=0.0):
        pid = PID(TRACK.kp, TRACK.ki, TRACK.kd, TRACK.i_limit)
        return follow_walls(*scan(y, yaw_deg), pid, 0.05)[0]

    def test_too_close_to_right_wall_steers_left(self, follow_walls):
        assert self.steer(follow_walls, y=-0.5) > 0.0

    def test_too_close_to_left_wall_steers_right(self, follow_walls):
        assert self.steer(follow_walls, y=0.5) < 0.0

    def test_turned_toward_left_wall_steers_right(self, follow_walls):
        assert self.steer(follow_walls, yaw_deg=15.0) < 0.0

    def test_turned_toward_right_wall_steers_left(self, follow_walls):
        assert self.steer(follow_walls, yaw_deg=-15.0) > 0.0

    def test_centered_goes_straight(self, follow_walls):
        assert self.steer(follow_walls) == pytest.approx(0.0, abs=0.02)

    def test_steering_is_limited(self, follow_walls):
        pid = PID(100.0, 0.0, 0.0, 1.0)
        steer, _ = follow_walls(*scan(y=-0.8), pid, 0.05)  # pursuit 은 오차 0.8 m 면 한계를 넘는다
        assert steer == pytest.approx(np.radians(TRACK.max_steer_deg))

    def test_one_wall_still_follows(self, follow_walls):
        angles = beam_angles()
        ranges = raycast(angles, [[-30.0, 0.5, 30.0, 0.5]])  # 왼쪽 벽만, half_width보다 가까움
        pid = PID(TRACK.kp, TRACK.ki, TRACK.kd, TRACK.i_limit)
        assert follow_walls(ranges, angles, pid, 0.05)[0] < 0.0

    def test_far_wall_counts_as_missing(self, follow_walls):
        # 파이프가 끝나면 NaN이 아니라 멀리 있는 교실 벽이 잡힌다. 그쪽으로 꺾으면 안 된다.
        angles = beam_angles()
        ranges = raycast(angles, [[-30.0, 6.0, 30.0, 6.0], [-30.0, -1.0, 30.0, -1.0]])
        pid = PID(TRACK.kp, TRACK.ki, TRACK.kd, TRACK.i_limit)
        assert follow_walls(ranges, angles, pid, 0.05)[0] == pytest.approx(0.0, abs=0.02)

    @pytest.mark.parametrize('mirror, sign', [(False, 1.0), (True, -1.0)])
    def test_corner_steers_toward_the_missing_wall(self, follow_walls, mirror, sign):
        # 왼쪽 벽이 끝났고 앞에 벽이 있다. 남은 벽만 따라가면 코너 정면으로 직진한다.
        segments = np.array([
            [-5.0, -1.0, 1.5, -1.0],  # 오른쪽(바깥) 벽
            [1.5, -1.0, 1.5, 6.0],    # 앞 벽
            [-5.0, 1.0, -1.0, 1.0],   # 왼쪽(안쪽) 벽, 차보다 뒤에서 끝난다
        ])
        if mirror:
            segments[:, [1, 3]] *= -1.0
        angles = beam_angles()
        pid = PID(TRACK.kp, TRACK.ki, TRACK.kd, TRACK.i_limit)
        steer, speed = follow_walls(raycast(angles, segments), angles, pid, 0.05)
        assert steer == pytest.approx(sign * np.radians(TRACK.max_steer_deg))
        assert speed == TRACK.speeds[-1]

    def test_pipe_gap_without_front_wall_is_not_a_corner(self, follow_walls):
        # Lab 3의 문과 같다. 앞에 벽이 없으면 꺾지 말고 남은 벽을 따라간다.
        angles = beam_angles()
        ranges = raycast(angles, [[-30.0, -1.0, 30.0, -1.0]])
        pid = PID(TRACK.kp, TRACK.ki, TRACK.kd, TRACK.i_limit)
        steer, _ = follow_walls(ranges, angles, pid, 0.05)
        assert steer == pytest.approx(0.0, abs=0.02)

    def test_no_walls_goes_straight_and_slow(self, follow_walls):
        angles = beam_angles()
        pid = PID(TRACK.kp, TRACK.ki, TRACK.kd, TRACK.i_limit)
        steer, speed = follow_walls(np.full(angles.size, np.nan), angles, pid, 0.05)
        assert steer == 0.0
        assert speed == TRACK.speeds[-1]
