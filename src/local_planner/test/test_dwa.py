"""DWA(core/dwa.py) 테스트. 파라미터는 safe.yaml 의 dwa_planner 값을 그대로 쓴다.

가짜 스캔(perception.core.synth)과 12/1 실차 스캔(data/samples/1201_*)으로 본다.
스캔은 LiDAR 기준이라 가짜 스캔은 후륜축이 원점이 되도록 세계를 lidar_x 만큼 옮겨 만든다.
"""
from dataclasses import fields
import pathlib

import numpy as np
import pytest
import yaml

from local_planner.core.dwa import DwaParams, arc, plan_dwa, scan_points, select, steer_candidates, steer_to_kappa
from perception.core.synth import beam_angles, box, corridor, raycast, to_car_frame

REPO = pathlib.Path(__file__).parents[3]
SAFE = yaml.safe_load((REPO / 'src' / 'bringup' / 'config' / 'safe.yaml').read_text())['dwa_planner']['ros__parameters']
P = DwaParams(**{f.name: SAFE[f.name] for f in fields(DwaParams)})
ANGLES = beam_angles()
SAMPLES = REPO / 'data' / 'samples'


def scan(segments, y=0.0, yaw_deg=0.0):
    """후륜축이 (0, y) 에서 yaw_deg 로 서 있을 때의 LiDAR 스캔."""
    yaw = np.radians(yaw_deg)
    return raycast(ANGLES, to_car_frame(segments, x=P.lidar_x * np.cos(yaw), y=y + P.lidar_x * np.sin(yaw),
                                        yaw_deg=yaw_deg))


def sample(name):
    ranges, angles = np.load(SAMPLES / name).astype(float).T
    return ranges, angles


class TestGeometry:

    def test_candidates_follow_the_real_steering_limits(self):
        s = np.degrees(steer_candidates(P.n_steer, P))
        assert s.min() == pytest.approx(-P.max_steer_right_deg)
        assert s.max() == pytest.approx(P.max_steer_left_deg)
        assert np.any(np.isclose(s, 0.0))

    def test_arc_matches_bicycle_model(self):
        k = steer_to_kappa(np.radians(13.0), P.wheelbase)
        assert 1.0 / k == pytest.approx(1.40, abs=0.01)  # 오른쪽 최대 13° 의 회전 반경
        end = arc(0.0, 0.0, 0.0, k, np.pi / 2 / k, 0.01)[-1]
        assert end[:2] == pytest.approx([1.0 / k, 1.0 / k], abs=1e-6)

    def test_invalid_beams_become_far_points(self):
        pts = scan_points(np.full(ANGLES.size, np.nan), ANGLES, P)
        d = np.hypot(pts[:, 0] - P.lidar_x, pts[:, 1])
        assert d == pytest.approx(np.full(len(pts), P.unknown_range), abs=P.voxel)

    def test_body_circles_cover_the_measured_footprint(self):
        # 12/3 줄자 실측 (docs/hardware.md): 후륜축 → 뒤 범퍼 0.125, LiDAR → 앞 범퍼 0.16, 차폭 0.29
        rear, front, half = -0.125, P.lidar_x + 0.16, 0.145
        xs = np.linspace(rear, front, 200)
        edge = np.concatenate([
            np.stack([xs, np.full_like(xs, half)], 1),                       # 옆면 (대칭이라 한쪽만)
            np.stack([np.full(50, rear), np.linspace(0, half, 50)], 1),      # 뒤 범퍼
            np.stack([np.full(50, front), np.linspace(0, half, 50)], 1),     # 앞 범퍼
        ])
        cx = np.asarray(P.body_circles_x)
        d = np.hypot(edge[:, :1] - cx[None, :], edge[:, 1:]).min(axis=1)
        assert d.max() <= P.body_radius + 1e-3   # 귀퉁이까지 원 안 (1 mm 반올림 여유)


class TestSynthetic:

    def test_straight_corridor_goes_straight(self):
        r = select(scan(corridor(1.1)), ANGLES, P)
        step = (P.max_steer_left_deg + P.max_steer_right_deg) / (P.n_steer - 1)
        assert r.valid and abs(np.degrees(r.steer)) <= 2 * step + 1e-6  # 후보 간격 두 칸 안

    @pytest.mark.parametrize('y, sign', [(0.2, -1), (-0.2, 1)])
    def test_off_center_steers_back(self, y, sign):
        assert np.sign(select(scan(corridor(1.1), y=y), ANGLES, P).steer) == sign

    def test_wall_right_ahead_is_invalid(self):
        wall = np.vstack([corridor(1.1), [[0.6, -1.0, 0.6, 1.0]]])
        valid, xs, ys, _ = plan_dwa(scan(wall), ANGLES, P)
        assert not valid and xs.size == 0 and ys.size == 0

    def test_box_in_lane_is_avoided(self):
        r = select(scan(np.vstack([corridor(1.4), box(1.3, 0.15, 0.3, 0.3)])), ANGLES, P)
        assert r.valid and r.steer < 0.0

    def test_target_reproduces_steer_with_pure_pursuit(self):
        # control/core/tracking.py 의 pure pursuit 이 이 목표점을 따라가면 고른 조향과 같다
        r = select(scan(corridor(1.1), y=0.2), ANGLES, P)
        x, y = r.target
        assert np.arctan(P.wheelbase * 2.0 * y / (x * x + y * y)) == pytest.approx(r.steer, abs=1e-6)
        assert np.hypot(x, y) <= 1.3  # wall_follow, gap_follow 의 lookahead_max 안


class TestRealScans:

    def test_dark_duct_does_not_stop(self):
        # 1201_2018 36 s: 유효 빔 47 %. 녹화 당시 GAP↔STOP 을 깜빡이며 기어갔다.
        r = select(*sample('1201_2018/scan_03605.npy'), P, prev_steer=0.13, speed=0.5)
        assert r.valid and r.free_len > 1.5

    def test_goal_decides_the_side_at_the_widened_corner(self):
        # 1201_2024 16.5 s: 넓어진 코너 앞. 실차는 왼쪽으로 꺾어 통과했다.
        # 21° 에서는 왼쪽으로 U 자로 말린 원호가 넓은 곳을 보고 goal 을 이겼다 → max_end_heading_deg (12/7)
        ranges, angles = sample('1201_2024/scan_01655.npy')
        left = select(ranges, angles, P, speed=0.6, goal=(1.0, 1.5)).steer
        right = select(ranges, angles, P, speed=0.6, goal=(1.0, -1.5)).steer
        assert left > 0.0 > right

    def test_right_exit_goal_turns_right_where_the_car_got_trapped(self):
        # 1201_2025 53.0 s: 오른쪽으로 꺾어야 하는데 실차는 움푹한 곳(왼쪽 앞)으로 들어가 갇혔다.
        ranges, angles = sample('1201_2025/scan_05302.npy')
        plain = select(ranges, angles, P, speed=0.6).steer
        with_goal = select(ranges, angles, P, speed=0.6, goal=(1.0, -1.5)).steer
        # 조향 한계 21° (12/7) 부터는 goal 없이도 오른쪽을 고른다. goal 이 그보다 왼쪽으로 끌면 안 된다
        assert with_goal < 0.0 and with_goal <= plain

    def test_duct_entry_facing_a_diagonal_wall_turns_into_the_corridor(self):
        # 1203_1554 34.4 s: 정면 0.8 m 에 대각 벽, 통로는 왼쪽 앞. wall_planner 는 벽을 못 찾아 직진했고
        # 35.8 s 에 0.23 m 앞에서 AEB 로 섰다. DWA 는 막히지 않은 왼쪽 원호를 고른다.
        r = select(*sample('1203_1554/scan_03440.npy'), P, prev_steer=np.radians(15.0), speed=0.4)
        assert r.valid and np.degrees(r.steer) > 5.0
