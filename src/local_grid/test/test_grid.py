"""local_grid core: 기억, 이동, 지우기, 가상 스캔. 스캔은 synth.py 의 가짜 통로(실제 bag 에 /scan 이 아직 없다)."""
import pathlib

import numpy as np
import pytest
import yaml

from local_grid.core.grid import (LIDAR, TAPE, LocalGrid, LocalGridParams, OdomHistory,
                                  PointMemory, StampAligner, drop_lidar_backed, merge_scan, occupancy,
                                  polar_ranges, to_angle_grid, to_car, to_world)
from perception.core.synth import beam_angles, corridor, raycast

SAFE = pathlib.Path(__file__).parents[2] / 'bringup' / 'config' / 'safe.yaml'
LASER = (0.27, 0.0)
INC = np.radians(0.24)
N = int(round(2 * np.pi / INC))
A_MIN = -np.pi


def params(**overrides):
    values = yaml.safe_load(SAFE.read_text())['local_grid']['ros__parameters']
    values.update(overrides)
    return LocalGridParams(**values)


def beam(scan, deg):
    return scan[int(round((np.radians(deg) - A_MIN) / INC)) % N]


def tape_line(y, x0, x1, step=0.05):
    xs = np.arange(x0, x1, step)
    return np.column_stack([xs, np.full(xs.size, y)])


def test_reversed_odom_is_unmirrored():
    # 11/24 bag: 왼쪽으로 돌며 앞으로 간 차를 부호가 뒤집힌 odom 은 (−x, y, −yaw) 로 적었다.
    g = LocalGrid(params(odom_reversed=True), LASER)
    g.add_odom(0.0, (0.0, 0.0, 0.0))
    g.add_odom(1.0, (-1.0, 0.2, -0.3))
    pose, travel = g.pose_at(1.0)
    assert pose == pytest.approx([1.0, 0.2, 0.3]) and travel == pytest.approx(np.hypot(1.0, 0.2))


def test_world_and_car_frames_are_inverse():
    pose = (1.0, -2.0, 0.7)
    pts = np.array([[1.0, 0.5], [-0.3, 2.0]])
    assert to_car(to_world(pts, pose), pose) == pytest.approx(pts)
    assert to_world([[1.0, 0.0]], (0.0, 0.0, np.pi / 2)).ravel() == pytest.approx([0.0, 1.0])


class TestOdomHistory:

    def test_interpolates_and_counts_travel(self):
        h = OdomHistory(keep_s=5.0)
        h.add(0.0, (0.0, 0.0, 0.0))
        h.add(1.0, (1.0, 0.0, 0.0))
        pose, travel = h.at(0.25)
        assert pose == pytest.approx([0.25, 0.0, 0.0]) and travel == pytest.approx(0.25)

    def test_yaw_interpolation_crosses_pi(self):
        h = OdomHistory(keep_s=5.0)
        h.add(0.0, (0.0, 0.0, np.pi - 0.1))
        h.add(1.0, (0.0, 0.0, -np.pi + 0.1))
        yaw = h.at(0.5)[0][2]
        assert np.cos(yaw) == pytest.approx(-1.0, abs=1e-6)

    def test_old_entries_are_dropped(self):
        h = OdomHistory(keep_s=1.0)
        for t in np.arange(0.0, 3.0, 0.1):
            h.add(t, (t, 0.0, 0.0))
        assert h.t[0] >= 1.8


class TestStampAligner:

    def test_constant_clock_offset_is_removed(self):
        # 11/24 bag: stamp 가 도착보다 2.477 s 이르다. 지연은 10 ms 안팎.
        a = StampAligner(window_s=5.0)
        delays = [0.012, 0.010, 0.015, 0.011]
        for i, d in enumerate(delays):
            t = 100.0 + 0.025 * i
            capture = a.capture_time(t - 2.477, t + d)
        # 실제로 찍힌 시각은 100.075. 최소 지연(10 ms)만큼 늦게 잡힌다
        assert capture == pytest.approx(100.075 + 0.010, abs=1e-6)

    def test_a_late_frame_keeps_its_own_capture_time(self):
        a = StampAligner(window_s=5.0)
        a.capture_time(0.0 - 2.477, 0.010)
        # 이 프레임은 큐에 0.3초 묶였다가 왔다. 찍힌 시각은 그대로 1.0 이어야 한다.
        assert a.capture_time(1.0 - 2.477, 1.3) == pytest.approx(1.0, abs=0.011)

    def test_old_samples_leave_the_window(self):
        a = StampAligner(window_s=1.0)
        a.capture_time(0.0, 0.0)              # 시계 차이 0
        assert a.capture_time(10.0 - 3.0, 10.0) == pytest.approx(10.0)  # 이제 3 s 차이만 남음


class TestPointMemory:

    def test_same_cell_keeps_only_the_newest(self):
        m = PointMemory(0.05)
        m.add([[1.01, 0.01]], TAPE, 0.0, 0.0)
        m.add([[1.02, 0.02]], TAPE, 0.5, 0.0)
        assert len(m.xy) == 1 and m.t[0] == 0.5

    def test_lidar_and_tape_in_the_same_cell_both_stay(self):
        m = PointMemory(0.05)
        m.add([[1.0, 0.0]], TAPE, 0.0, 0.0)
        m.add([[1.0, 0.0]], LIDAR, 0.0, 0.0)
        assert len(m.xy) == 2

    @pytest.mark.parametrize('now, travel, kept', [
        (0.5, 0.5, 1),    # 둘 다 한도 안
        (1.5, 0.5, 0),    # 시간이 지남
        (0.5, 1.5, 0),    # 많이 달림
    ])
    def test_forgets_by_time_or_distance(self, now, travel, kept):
        m = PointMemory(0.05)
        m.add([[1.0, 0.0]], TAPE, 0.0, 0.0)
        m.forget(now, travel, max_age_s=1.0, max_travel_m=1.0, center=(0, 0, 0), half_size=3.0)
        assert len(m.xy) == kept


class TestPolar:

    def test_point_lands_on_its_angle(self):
        scan = polar_ranges([[1.0, 1.0]], (0.0, 0.0), A_MIN, INC, N, 0.05, 0.1, 10.0)
        assert beam(scan, 45.0) == pytest.approx(np.sqrt(2))
        assert np.isnan(beam(scan, -45.0))

    def test_sparse_tape_has_no_holes(self):
        # 5 cm 간격 점이어도 빔이 사이로 새어 나가면 안 된다. 왼쪽 0.6 m 의 선을 ±30° 안에서 본다.
        scan = polar_ranges(tape_line(0.6, 0.5, 3.0), (0.0, 0.0), A_MIN, INC, N, 0.05, 0.1, 10.0)
        deg = np.arange(15.0, 50.0, 0.24)
        assert np.all(np.isfinite([beam(scan, d) for d in deg]))

    def test_nearest_point_wins(self):
        scan = polar_ranges([[2.0, 0.0], [1.0, 0.0]], (0.0, 0.0), A_MIN, INC, N, 0.05, 0.1, 10.0)
        assert beam(scan, 0.0) == pytest.approx(1.0)

    def test_range_is_measured_from_the_laser(self):
        scan = polar_ranges([[1.27, 0.0]], LASER, A_MIN, INC, N, 0.05, 0.1, 10.0)
        assert beam(scan, 0.0) == pytest.approx(1.0)

    def test_point_on_top_of_the_laser_is_ignored(self):
        # 시뮬레이터 시작 직후 LiDAR 1 cm 앞의 점 하나가 ±68° 를 덮어 벽이 1 cm 로 보였다.
        scan = polar_ranges([[0.01, 0.0], [1.0, 0.6]], (0.0, 0.0), A_MIN, INC, N, 0.05, 0.1, 10.0)
        assert np.isnan(beam(scan, -40.0)) and np.isnan(beam(scan, 0.0))
        assert np.isfinite(beam(scan, np.degrees(np.arctan2(0.6, 1.0))))

    def test_to_angle_grid_keeps_a_lidar_scan(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.2))
        out = to_angle_grid(ranges, angles, A_MIN, INC, N)
        assert beam(out, 90.0) == pytest.approx(0.6, abs=0.01)
        assert np.isnan(beam(out, 180.0))      # TEA 의 뒤쪽 사각


def test_merge_prefers_the_current_lidar_and_adds_tape():
    now = np.array([1.0, np.nan, np.nan, 2.0])
    memory = np.array([0.9, 1.5, np.nan, np.nan])
    tape = np.array([np.nan, np.nan, 0.7, 1.0])
    assert merge_scan(now, memory, tape) == pytest.approx([1.0, 1.5, 0.7, 1.0], nan_ok=True)


class TestStandingObject:

    def test_blob_whose_base_touches_lidar_is_dropped(self):
        sign = tape_line(0.0, 1.0, 2.0)                 # 1 m 앞에서 시작해 뒤로 번진 덩어리
        tape = tape_line(0.6, 0.5, 2.0)
        pts = np.vstack([sign, tape])
        ids = np.r_[np.full(len(sign), 1), np.full(len(tape), 2)]
        keep = drop_lidar_backed(pts, ids, np.array([[1.0, 0.02]]), radius=0.1)
        assert not keep[ids == 1].any() and keep[ids == 2].all()

    def test_nothing_dropped_without_lidar(self):
        assert drop_lidar_backed(tape_line(0.6, 0.5, 2.0), np.ones(30, int),
                                 np.empty((0, 2)), 0.1).all()


class TestLocalGrid:

    def drive(self, grid, x, t):
        grid.add_odom(t, (x, 0.0, 0.0))

    def test_tape_seen_ahead_stays_beside_the_car(self):
        # 차선 구간: 벽이 없고 왼쪽 0.6 m 에 테이프. 1.0~2.0 m 앞에서 본 뒤 1.5 m 를 달린다.
        g = LocalGrid(params(max_age_s=5.0, max_travel_m=5.0), LASER)
        self.drive(g, 0.0, 0.0)
        g.add_tape(tape_line(0.6, 1.0, 2.0), np.ones(20, int), 0.0, 0.0)
        before = g.scan(0.0, None, None, A_MIN, INC, N)
        assert np.isnan(beam(before, 90.0))            # 아직 옆에는 없다
        self.drive(g, 1.5 - LASER[0], 1.0)              # LiDAR 가 테이프 구간 한가운데 옆에 온다
        after = g.scan(1.0, None, None, A_MIN, INC, N)
        assert beam(after, 90.0) == pytest.approx(0.6, abs=0.05)

    def test_odom_jump_clears_the_memory(self):
        g = LocalGrid(params(), LASER)
        self.drive(g, 0.0, 0.0)
        g.add_tape(tape_line(0.6, 1.0, 2.0), np.ones(20, int), 0.0, 0.0)
        assert len(g.memory.xy) > 0
        g.add_odom(0.05, (-1.2, -3.2, -1.57))          # 시뮬레이터 리셋: 한 번에 3 m 이동
        assert len(g.memory.xy) == 0 and g.odom.t.size == 1

    def test_camera_age_is_compensated(self):
        # 영상은 0.0초에 찍혔고 0.1초에 도착했다. 그동안 0.1 m 갔다. 점은 찍힌 시각의 위치로 놓여야 한다.
        g = LocalGrid(params(), LASER)
        self.drive(g, 0.0, 0.0)
        self.drive(g, 0.1, 0.1)
        g.camera_clock.capture_time(-0.5, -0.5)          # 평소 지연은 0 (시계가 맞는 카메라)
        g.add_tape([[1.0 + LASER[0], 0.0]], [1], stamp=0.0, arrival=0.1)
        scan = g.scan(0.1, None, None, A_MIN, INC, N)
        assert beam(scan, 0.0) == pytest.approx(0.9, abs=0.03)

    def test_rear_blind_spot_is_filled_from_memory(self):
        angles = beam_angles()                          # 300°, 뒤 60° 없음
        ranges = raycast(angles, corridor(1.2))
        g = LocalGrid(params(), LASER)
        self.drive(g, 0.0, 0.0)
        g.add_lidar(ranges, angles, 0.0)
        self.drive(g, 0.5, 0.5)
        g.add_lidar(ranges, angles, 0.5)                # 통로가 길어서 같은 스캔
        scan = g.scan(0.5, ranges, angles, A_MIN, INC, N)
        # 뒤쪽 155°: 지금 스캔에는 없지만 0.5 m 전에 본 벽이 남아 있다 (0.6 / sin 25° = 1.42 m)
        assert np.isnan(beam(to_angle_grid(ranges, angles, A_MIN, INC, N), 155.0))
        # 비스듬한 벽은 칸 하나가 ±1° 를 가려서 조금 가깝게 나온다 (안전한 쪽 오차)
        expected = 0.6 / np.sin(np.radians(25.0))
        assert expected - 0.1 <= beam(scan, 155.0) <= expected + 0.02
        assert beam(scan, 90.0) == pytest.approx(0.6, abs=0.02)

    def test_memory_can_be_switched_off(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.2))
        g = LocalGrid(params(lidar_memory=False), LASER)
        g.add_lidar(ranges, angles, 0.0)
        assert np.isnan(beam(g.scan(0.0, ranges, angles, A_MIN, INC, N), 180.0))

    def test_tape_never_hides_a_closer_lidar_wall(self):
        angles = beam_angles()
        ranges = raycast(angles, corridor(1.2))
        g = LocalGrid(params(), LASER)
        g.add_tape(tape_line(0.9, -1.0, 3.0), np.ones(80, int), 0.0, 0.0)
        scan = g.scan(0.0, ranges, angles, A_MIN, INC, N)
        assert beam(scan, 90.0) == pytest.approx(0.6, abs=0.02)

    def test_debug_grid_marks_both_kinds(self):
        grid = occupancy(np.array([[1.0, 0.0], [0.0, 1.0]]), np.array([TAPE, LIDAR]), 6.0, 0.05)
        assert grid[60, 80] == 100 and grid[80, 60] == 50
