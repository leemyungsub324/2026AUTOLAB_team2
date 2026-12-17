"""DWA(core/dwa.py) 테스트. 파라미터는 safe.yaml 의 dwa_planner 값을 그대로 쓴다.

가짜 스캔(perception.core.synth)과 12/1 실차 스캔(data/samples/1201_*)으로 본다.
스캔은 LiDAR 기준이라 가짜 스캔은 후륜축이 원점이 되도록 세계를 lidar_x 만큼 옮겨 만든다.
"""
from dataclasses import fields
import pathlib

import numpy as np
import pytest
import yaml

from dataclasses import replace

from local_planner.core.dwa import (DwaParams, arc, clear_speed, despike_plan, plan_dwa, plan_speed, plan_terms, scan_points, select, smooth_plan,
                                    speed_limited, speed_to_clearance, steer_candidates, steer_to_kappa, stop_speed)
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


FAST_YAML = yaml.safe_load((REPO / 'src' / 'bringup' / 'config' / 'fast.yaml').read_text())['dwa_planner']['ros__parameters']
FAST = replace(P, **FAST_YAML)


class TestFast:
    """고속 (fast.yaml). safe 는 꺼져 있어 예전과 같다."""

    def test_safe_is_off(self):
        assert speed_limited(P, 2.0) == (P, P)
        r = select(scan(corridor(1.2, 6.0)), ANGLES, P, speed=2.0)
        assert plan_speed(r, P, None, 2.0) == float('inf')
        assert speed_to_clearance(float('inf'), r.clearance, P) == r.clearance

    def test_steer_limit_shrinks_with_speed(self):
        slow, _ = speed_limited(FAST, 1.0)
        fast, tail = speed_limited(FAST, 2.0)
        assert slow.max_steer_left_deg == pytest.approx(P.max_steer_left_deg)
        assert fast.max_steer_left_deg == pytest.approx(np.degrees(np.arctan(P.wheelbase * FAST.max_lat_accel / 4.0)))
        assert tail.max_steer_left_deg == pytest.approx(P.max_steer_left_deg)   # 2단은 plan_speed 가 감속
        assert fast.horizon == pytest.approx(2.6) and fast.commit_dist == pytest.approx(1.2)

    def test_stop_speed_stops_within_the_distance(self):
        v = stop_speed(1.5, FAST)
        assert v * FAST.latency + v * v / (2 * FAST.brake_decel) == pytest.approx(1.5 - FAST.stop_margin)

    def test_corner_from_memory_slows_down_before_lidar_sees_it(self):
        r = select(scan(corridor(1.2, 6.0)), ANGLES, FAST, speed=2.0)
        near = plan_speed(r, FAST, 1.0, 2.0)
        assert near == pytest.approx(np.sqrt(FAST.max_lat_accel * FAST.corner_radius + 2 * FAST.brake_decel * (1.0 - FAST.corner_radius)))
        assert near < plan_speed(r, FAST, None, 2.0)

    def test_planned_speed_comes_back_from_the_follower(self):
        # wall_follow 의 speed_from_front 에 넣으면 계획 속도가 다시 나와야 한다
        for v in (1.2, 1.8, 2.2):
            c = speed_to_clearance(v, 3.0, FAST)
            back = np.interp(c, [FAST.follow_slow_dist, FAST.follow_fast_dist],
                             [FAST.follow_min_speed, FAST.follow_max_speed])
            assert back == pytest.approx(v)
        c = speed_to_clearance(1.8, 3.0, FAST)
        assert speed_to_clearance(1.8, c - 0.05, FAST) == c - 0.05   # 원래 clearance 보다 크게 보내지 않는다

    def test_real_corner_scan_slows_down_at_speed(self):
        # 1201_2024 넓어진 코너 앞: 2 m/s 로 들어오면 크게 꺾는 길을 골라 코너 속도 근처로 줄인다
        r = select(*sample('1201_2024/scan_01655.npy'), FAST, speed=2.0)
        assert r.valid and plan_speed(r, FAST, None, 2.0) < 2.0

    def test_tail_curve_leaves_room_to_brake_on_the_first_stage(self):
        # 12/10: 2단 곡률은 "1단 길이(지연 동안 간 거리 뺌) 안에 그 속도까지 줄일 수 있게" 로 본다.
        # 1203_1726 폭 1 m 덕트 직선을 1.5 m/s 로 보고, 2단만 21° 로 꺾었다고 바꿔 넣는다.
        # 12/11 부터 fast 는 tail_credit=False (아래 테스트). 이 규칙은 tail_credit=True 일 때다.
        fc = replace(FAST, tail_credit=True, tail_credit_clear=0.0)
        r = replace(select(*sample('1203_1726/scan_duct_fast.npy'), fc, speed=1.5),
                    steer=0.0, tail_steer=np.radians(21.0), tail_gentle=np.radians(21.0))
        p1 = speed_limited(fc, 1.5)[0]
        curve = np.sqrt(fc.max_lat_accel / steer_to_kappa(np.radians(21.0), fc.wheelbase))
        brake = p1.commit_dist - 1.5 * fc.latency
        tail = np.sqrt(curve ** 2 + 2 * fc.brake_decel * brake)
        v = plan_speed(r, fc, None, 1.5)
        assert v > curve + 0.3                      # 예전에는 1.59 에 묶였다
        assert v <= tail + 1e-9                     # 그래도 1단 안에 줄일 수 있는 속도까지만

    def test_tail_curve_is_matched_now_without_credit(self):
        # 12/11: 줄일 거리를 주면 다음 스캔도 또 줘서 결국 미룬다 (시뮬 S자 굽이 충돌). tail_credit=False 면 바로 맞춘다.
        # 12/12 fast 는 1단 여유가 tail_credit_clear 이상일 때만 준다 (TestPlanTerms.test_tail_credit_only_with_room)
        fs = replace(FAST, tail_credit=False)
        r = replace(select(*sample('1203_1726/scan_duct_fast.npy'), fs, speed=1.5),
                    steer=0.0, tail_steer=np.radians(21.0), tail_gentle=np.radians(21.0))
        curve = np.sqrt(fs.max_lat_accel / steer_to_kappa(np.radians(21.0), fs.wheelbase))
        assert plan_speed(r, fs, None, 1.5) <= curve + 1e-9
        assert plan_terms(r, fs, None, 1.5)['tail'] == pytest.approx(curve)

    def test_tail_curve_is_immediate_when_the_first_stage_is_used_up_by_latency(self):
        # 지연 동안 1단을 다 가 버리면 줄일 거리가 없다 → 예전처럼 2단 곡률 속도 그대로
        p = replace(FAST, commit_time=0.0, commit_dist=0.3)
        r = replace(select(*sample('1203_1726/scan_duct_fast.npy'), p, speed=2.0),
                    steer=0.0, tail_steer=np.radians(21.0), tail_gentle=np.radians(21.0))
        curve = np.sqrt(p.max_lat_accel / steer_to_kappa(np.radians(21.0), p.wheelbase))
        assert plan_speed(r, p, None, 2.0) <= curve + 1e-9


class TestPlanTerms:
    """12/11: plan_speed 를 항목별로 나눠 /dwa_state 에 원인을 내고, 올릴 때만 천천히 (TODO week15 3)."""

    def test_terms_min_is_plan_speed(self):
        r = select(*sample('1201_2024/scan_01655.npy'), FAST, speed=2.0)
        t = plan_terms(r, FAST, 1.5, 2.0)
        assert set(t) >= {'curve', 'tail', 'stop', 'clear', 'corner'}
        assert min(t.values()) == pytest.approx(plan_speed(r, FAST, 1.5, 2.0))
        assert plan_terms(r, P, 1.5, 2.0) == {}            # safe 는 꺼짐

    def test_smooth_plan_rises_slowly_and_falls_at_once(self):
        dt = 0.05
        assert smooth_plan(3.1, 1.0, dt, FAST) == pytest.approx(1.0 + FAST.plan_rise * dt)
        assert smooth_plan(1.0, 3.1, dt, FAST) == 1.0
        assert smooth_plan(3.1, None, dt, FAST) == 3.1
        assert smooth_plan(3.1, 1.0, dt, P) == 3.1          # safe 는 꺼짐

    def test_tail_gentle_is_free_and_gentler(self):
        # 12/12: 끝까지 안 막히는 2단 중 가장 완만한 조향. 점수로 고른 2단보다 덜 꺾고, 그 2단도 끝까지 안 막힌다
        for name in ('1201_2024/scan_01655.npy', '1210_1739/scan_corner_stuck.npy', '1210_1739/scan_box_ahead.npy'):
            ranges, angles = sample(name)
            r = select(ranges, angles, FAST, speed=1.5)
            assert abs(r.tail_gentle) <= abs(r.tail_steer) + 1e-9

    def test_gentlest_tail_allows_more_speed(self):
        r = select(*sample('1201_2024/scan_01655.npy'), FAST, speed=2.0)
        sharp = replace(r, tail_gentle=r.tail_steer)
        t_g = plan_terms(r, replace(FAST, tail_credit=False), None, 2.0)['tail']
        t_s = plan_terms(sharp, replace(FAST, tail_credit=False), None, 2.0)['tail']
        assert t_g >= t_s - 1e-9

    def test_tail_credit_only_with_room(self):
        # 1단 여유가 tail_credit_clear 아래면 줄일 거리를 주지 않는다 (좁은 S 자에서는 지금 맞춘다)
        r = select(*sample('1201_2024/scan_01655.npy'), FAST, speed=1.0)
        roomy, tight = replace(r, stem_clear=FAST.tail_credit_clear + 0.1), replace(r, stem_clear=FAST.tail_credit_clear - 0.1)
        strict = plan_terms(r, replace(FAST, tail_credit=False), None, 1.0)['tail']
        assert plan_terms(tight, FAST, None, 1.0)['tail'] == pytest.approx(strict)
        assert plan_terms(roomy, FAST, None, 1.0)['tail'] >= strict

    def test_flicker_is_filtered(self):
        # 1.0 ↔ 3.1 을 20 Hz 로 오가는 계획 속도: 걸러진 값은 1.0 + 3.5 × 0.05 를 넘지 않는다
        v, out = None, []
        for raw in [1.0, 3.1] * 10:
            v = smooth_plan(raw, v, 0.05, FAST)
            out.append(v)
        assert max(out) <= 1.0 + FAST.plan_rise * 0.05 + 1e-9


BOX = np.load(SAMPLES / '1216_2307' / 'box_approach.npz')


def box_frame(i, p):
    """1216_2307 20.25~21.10 s 박스 접근 i 번째 스캔을 녹화 때의 이전 조향·속도·goal 로 다시 고른다."""
    g = None if np.isnan(BOX['goal_x'][i]) else (float(BOX['goal_x'][i]), float(BOX['goal_y'][i]))
    v = float(BOX['speed'][i])
    r = select(BOX['ranges'][i].astype(float), BOX['angles'].astype(float), p, float(BOX['prev_steer'][i]), v, goal=g)
    return r, v, float(BOX['corner'][i])


class TestClearCredit:
    """12/17: 좁은 틈(clear) 속도를 그 점에 닿을 때까지 맞춘다 (clear_speed). 1216 bag 박스 앞 과감속."""

    def test_narrow_point_beside_the_car_is_the_old_rule(self):
        old = np.interp(0.06, [FAST.clear_slow, FAST.clear_fast], [FAST.follow_min_speed, FAST.follow_max_speed])
        assert clear_speed(np.array([0.0, 0.3]), np.array([0.06, 0.2]), 1.5, FAST) == pytest.approx(old)

    def test_can_brake_to_the_narrow_point_speed(self):
        s, c, v = np.array([0.0, 0.5, 1.0]), np.array([0.3, 0.3, 0.03]), 1.5
        out = clear_speed(s, c, v, FAST)
        room = 1.0 - v * FAST.latency
        assert out == pytest.approx(np.sqrt(FAST.follow_min_speed ** 2 + 2 * FAST.brake_decel * room))
        assert out * out - 2 * FAST.brake_decel * room <= FAST.follow_min_speed ** 2 + 1e-9

    def test_box_one_metre_ahead_is_not_slowed_now(self):
        # 20.35 s: 박스가 정면 약 1 m, 박스 옆을 지날 원호의 최소 여유 0.01 m (0.87 m 앞). 예전 규칙은 바로 0.6 m/s
        old = replace(FAST, clear_credit=False)
        r, v, corner = box_frame(2, FAST)
        assert r.stem_clear < FAST.clear_slow and r.stem_s[int(np.argmin(r.stem_c))] > 0.8
        assert plan_terms(r, old, corner, v)['clear'] == pytest.approx(FAST.follow_min_speed)
        assert plan_terms(r, FAST, corner, v)['clear'] > 1.4

    def test_beside_the_box_is_as_slow_as_before(self):
        # 20.90 s 이후: 좁은 곳이 지연 거리 안(차 옆)이라 줄일 거리가 없다 → 예전과 같다
        old = replace(FAST, clear_credit=False)
        for i in range(13, len(BOX['t'])):
            r, v, corner = box_frame(i, FAST)
            assert plan_terms(r, FAST, corner, v)['clear'] == pytest.approx(plan_terms(r, old, corner, v)['clear'])

    def test_never_faster_than_the_old_rule_allows_at_the_box(self):
        # 새 규칙은 예전보다 느려지지 않고, stop(설 거리) 항은 건드리지 않는다
        old = replace(FAST, clear_credit=False)
        for i in range(len(BOX['t'])):
            r, v, corner = box_frame(i, FAST)
            new_t, old_t = plan_terms(r, FAST, corner, v), plan_terms(r, old, corner, v)
            assert new_t['clear'] >= old_t['clear'] - 1e-9
            assert new_t['stop'] == old_t['stop']


class TestDespike:
    """12/17: 편의 항의 한 장짜리 급락을 거른다 (despike_plan)."""

    def run(self, seq, p=FAST):
        h, out = [], []
        for terms in seq:
            v, h = despike_plan(terms, h, p)
            out.append(v)
        return out

    def test_one_frame_dip_is_ignored(self):
        seq = [{'clear': 2.0, 'stop': 3.0}, {'clear': 2.0, 'stop': 3.0}, {'clear': 0.6, 'stop': 3.0}, {'clear': 2.0, 'stop': 3.0}]
        assert self.run(seq)[2] == pytest.approx(2.0)

    def test_two_frames_low_pass_with_one_frame_delay(self):
        seq = [{'clear': 2.0, 'stop': 3.0}] * 2 + [{'clear': 0.6, 'stop': 3.0}] * 2
        assert self.run(seq)[2:] == pytest.approx([2.0, 0.6])

    def test_stop_is_never_filtered(self):
        seq = [{'curve': 2.0, 'stop': 3.0}] * 2 + [{'curve': 2.0, 'stop': 0.3}]
        assert self.run(seq)[-1] == pytest.approx(0.3)

    def test_off_and_safe(self):
        assert despike_plan({}, [1.0], FAST) == (float('inf'), [])
        seq = [{'clear': 2.0}] * 2 + [{'clear': 0.6}]
        assert self.run(seq, replace(FAST, plan_despike_n=1))[-1] == pytest.approx(0.6)

    def test_box_approach_has_fewer_dips(self):
        # 1216_2307 박스 접근 18장: 예전 규칙(clear 지금 맞춤, 거르기 없음)과 계획 속도(smooth_plan 뒤) 평균을 비교한다
        def plan(p):
            vs, v_prev, h = [], None, []
            for i in range(len(BOX['t'])):
                r, v, corner = box_frame(i, p)
                clean, h = despike_plan(plan_terms(r, p, corner, v), h, p)
                v_prev = smooth_plan(clean, v_prev, 0.05, p)
                vs.append(v_prev)
            return np.array(vs)
        old = plan(replace(FAST, clear_credit=False, plan_despike_n=1))
        new = plan(FAST)
        assert np.min(old) == pytest.approx(FAST.follow_min_speed)
        assert np.min(new) > 1.0 and new.mean() > old.mean() + 0.3
