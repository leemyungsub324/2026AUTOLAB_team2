"""tools/odom_check/analysis.py 테스트. ROS 없이 돈다.

샘플 (data/samples/README.md)
- 1203_1727/odom_check.npz: 0~100 s. 게인 −0.934 로 주행, 70~80 s 에 사람이 차를 들고 돌렸다
- 1203_1554/odom_check.npz: 25~80 s. 게인 −0.791, 0.4 m/s 코너에서 스톨 (71.7~74.1 s)
"""
import pathlib

import numpy as np
import pytest

from odom_check import analysis

SAMPLES = pathlib.Path(__file__).resolve().parents[2] / 'data' / 'samples'
CFG_1727 = {'wheelbase': 0.323, 'servo_gain': -0.934, 'servo_offset': 0.5728}
CFG_1554 = {'wheelbase': 0.323, 'servo_gain': -0.791, 'servo_offset': 0.5728}


def load(name):
    d = np.load(SAMPLES / name / 'odom_check.npz')
    return {k: d[k].astype(float) for k in d.files}


def rows_by_name(rows):
    return {name: (seconds, odom, gyro) for name, seconds, odom, gyro in rows}


class TestDistanceGain:
    def test_odom_measuring_long_means_bigger_gain(self):
        # odom 이 5.45 m, 줄자 5.0 m → 9 % 길다 → 게인 3600 → 3924
        assert analysis.new_erpm_gain(3600.0, 5.45, 5.0) == pytest.approx(3924.0)

    def test_runs_split_at_stops(self):
        t = np.arange(0, 20, 0.02)
        v = np.where((t > 2) & (t < 7), 0.8, 0.0) + np.where((t > 10) & (t < 16), 0.6, 0.0)
        found = analysis.runs(t, v, 0.1, 2.0)
        assert len(found) == 2
        assert analysis.distance(t, v, *found[0]) == pytest.approx(0.8 * 5, rel=0.02)
        assert analysis.distance(t, v, *found[1]) == pytest.approx(0.6 * 6, rel=0.02)

    def test_runs_in_real_bag(self):
        d = load('1203_1727')
        found = analysis.runs(d['odom'][:, 0], d['odom'][:, 1], 0.1, 2.0)
        assert len(found) >= 4                               # 0~100 s 에 직선·코너 여러 번
        assert all(end > start for start, end in found)


class TestYaw:
    def test_current_gain_matches_gyro_while_driving(self):
        d = load('1203_1727')
        rows, _ = analysis.yaw_breakdown(d['odom'], d['imu'], d['servo'], d['cmd'], CFG_1727, 0.14, 0.05, 20.0)
        seconds, odom, gyro = rows_by_name(rows)['주행 합계']
        assert abs(gyro) > 90
        assert 0.9 < odom / gyro < 1.15                     # 실측 1.05

    def test_carried_car_is_not_an_odom_error(self):
        # 70~80 s: 모터 명령 0, 자이로 최대 160 °/s. 사람이 들고 돌렸다. odom 은 0 이 맞다
        d = load('1203_1727')
        rows, _ = analysis.yaw_breakdown(d['odom'], d['imu'], d['servo'], d['cmd'], CFG_1727, 0.14, 0.05, 20.0)
        seconds, odom, gyro = rows_by_name(rows)['들고 옮김']
        assert odom == 0.0
        assert abs(gyro) > 40                                # 70 s +155°, 30·95 s 에 반대로 −84° → 합 +64°
        assert abs(rows_by_name(rows)['정지'][2]) < 10       # 남은 정지 시간의 자이로는 거의 0

    def test_old_gain_overestimates_yaw(self):
        # 1203_1554 는 −0.791 (받침대 값). odom yaw 가 자이로보다 15 % 넘게 크다
        d = load('1203_1554')
        rows, _ = analysis.yaw_breakdown(d['odom'], d['imu'], d['servo'], d['cmd'], CFG_1554, 0.14, 0.05, 20.0)
        seconds, odom, gyro = rows_by_name(rows)['주행 합계']
        assert odom / gyro > 1.15


class TestCircle:
    def synthetic(self, servo_value, delta_deg, speed, seconds=12.0):
        t = np.arange(0, seconds, 0.02)
        wz = speed * np.tan(np.radians(delta_deg)) / 0.323
        servo = np.column_stack([t, np.full_like(t, servo_value)])
        odom = np.column_stack([t, np.full_like(t, speed), np.zeros_like(t)])
        imu = np.column_stack([t, np.full_like(t, np.degrees(wz))])
        return servo, odom, imu

    def test_radius_and_angle(self):
        servo, odom, imu = self.synthetic(0.20, 24.0, 0.8)
        (seg,) = analysis.circle_segments(servo, odom, imu, CFG_1727, 0.0, 0.002, 3.0, 1.0, 0.2)
        assert seg['odom_deg'] == pytest.approx(24.0, abs=0.2)
        assert seg['radius'] == pytest.approx(0.323 / np.tan(np.radians(24.0)), rel=0.01)
        assert seg['left']

    def test_tape_diameter_gives_true_angle_and_distance_ratio(self):
        # odom 이 10 % 빠르게 재면: 원은 실제 24°, odom 으로는 반경이 10 % 커 보인다
        true_deg, speed = 24.0, 0.8
        servo, odom, imu = self.synthetic(0.20, true_deg, speed)
        odom[:, 1] *= 1.10
        (seg,) = analysis.circle_segments(servo, odom, imu, CFG_1727, 0.0, 0.002, 3.0, 1.0, 0.2)
        assert seg['odom_deg'] < true_deg - 1.5
        diameter = 2 * 0.323 / np.tan(np.radians(true_deg))
        deg, ratio = analysis.circle_with_tape(seg, diameter, 0.323)
        assert deg == pytest.approx(true_deg, abs=0.1)
        assert ratio == pytest.approx(1.10, rel=0.01)

    def test_straight_segment_is_skipped(self):
        servo, odom, imu = self.synthetic(0.5728, 0.0, 0.8)
        assert analysis.circle_segments(servo, odom, imu, CFG_1727, 0.0, 0.002, 3.0, 1.0, 0.2) == []

    def test_fit_gain_through_offset(self):
        gain = -0.9
        degs = np.array([24.0, 12.0, -20.0])
        values = 0.5728 + gain * np.radians(degs)
        assert analysis.fit_servo_gain(values, degs, 0.5728) == pytest.approx(gain)


class TestStall:
    def test_slow_corner_is_noisy_and_fast_is_clean(self):
        d = load('1203_1554')
        rows = analysis.stall_table(d['cmd'], d['core'], d['odom'], 3600.0, 1.5, 0.5)
        stall = [r for r in rows if r['start'] == pytest.approx(71.7, abs=0.3)]
        assert stall, [round(r['start'], 1) for r in rows]
        assert stall[0]['cmd_mps'] == pytest.approx(0.4, abs=0.01)
        assert stall[0]['erpm_sd'] > 250                      # 0.4 m/s 코너: ERPM 이 ±350 흔들림
        assert stall[0]['cur_max'] > 60                       # 전류가 70 A 넘게 튄다
        fast = [r for r in rows if r['cmd_mps'] > 0.9]
        assert fast and all(r['erpm_sd'] < 200 for r in fast)

    def test_tiny_command_is_ignored(self):
        t = np.arange(0, 5, 0.02)
        cmd = np.column_stack([t, np.full_like(t, 70.0)])     # 0.02 m/s: VESC 가 0 으로 본다
        core = np.column_stack([t, np.zeros_like(t), np.zeros_like(t), np.zeros_like(t)])
        odom = np.column_stack([t, np.zeros_like(t), np.zeros_like(t)])
        assert analysis.stall_table(cmd, core, odom, 3600.0, 1.5, 0.5) == []

    def test_by_speed_groups(self):
        rows = [{'start': 0, 'end': 2, 'cmd_mps': 0.4, 'erpm_sd': 400, 'cur_med': 20, 'cur_max': 80, 'odom_ratio': 0.8},
                {'start': 5, 'end': 7, 'cmd_mps': 0.8, 'erpm_sd': 100, 'cur_med': 17, 'cur_max': 30, 'odom_ratio': 1.0}]
        out = analysis.stall_by_speed(rows, [0.35, 0.45, 0.85])
        assert [o['n'] for o in out] == [1, 1]
        assert out[0]['erpm_sd'] == 400
