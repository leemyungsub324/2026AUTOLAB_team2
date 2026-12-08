"""덕트 출구 판정(/course_remaining)과 출구 blending 테스트 (12/8). FSM 규칙 자체는 test_fsm.py."""
from unittest import mock

import numpy as np
import pytest

from mode_manager.core.fsm import Mode, Observation
from mode_manager.core.manager import ModeManager, blend_command
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, corridor, raycast

ANGLES = beam_angles()
SCAN = raycast(ANGLES, corridor(2.0))
OBSERVE = 'mode_manager.core.manager.observe'
DT = 1.0 / 30.0
# 출구 직전: 양쪽 덕트가 아직 보이고 차선도 보인다
EXIT_OBS = Observation(False, False, True, True, True)
# 판단 로직만 본다. 속도 제한, 조향 필터, 전환 직후 조향 속도 제한은 끈다
PLAIN = {'min_speed': 0.0, 'max_accel': np.inf, 'max_decel': np.inf, 'steer_guard_s': 0.0,
         'transition_s': 0.0}


def manager(**overrides):
    return ModeManager(make_params(**{**PLAIN, **overrides}))


def run(m, remaining, steps, t0=0.0, obs=EXIT_OBS, wall=(0.0, 2.0), lane=(np.radians(-10), 1.0)):
    """steps 번 스캔. 매번 코스 남은 거리, 두 제어기 명령, 관측을 넣는다. (마지막 출력, 다음 시각)"""
    out, t = None, t0
    with mock.patch(OBSERVE, return_value=obs):
        for _ in range(steps):
            m.on_course(remaining, t)
            m.on_odom(1.0, t)
            m.on_command(Mode.WALL, *wall, t)
            m.on_command(Mode.LANE, *lane, t)
            m.on_scan(SCAN, ANGLES, t)
            out = m.output(t)
            t += DT
    return out, t


class TestExitZone:

    def test_unknown_without_course_memory(self):
        m = manager()
        assert m.exit_zone(0.0) is None

    def test_nan_means_unknown(self):
        m = manager()
        m.on_course(np.nan, 0.0)
        assert m.exit_zone(0.0) is None

    def test_stale_course_means_unknown(self):
        m = manager()
        m.on_course(20.0, 0.0)
        m.on_course(1.0, 0.1)
        assert m.exit_zone(0.1) is True
        assert m.exit_zone(0.1 + m.p.course_timeout_s + 0.01) is None

    def test_needs_a_far_value_first(self):
        # 덕트 입구에서 코스 기억이 다시 시작되기 전에는 지난 바퀴의 0 이하 값이 온다. 출구로 보면 안 된다
        m = manager()
        m.on_course(-0.1, 0.0)
        assert m.exit_zone(0.0) is False
        m.on_course(16.0, 0.1)
        m.on_course(m.p.lane_exit_m - 0.1, 0.2)
        assert m.exit_zone(0.2) is True

    def test_past_the_end_still_counts_as_exit(self):
        # 코스 기억은 끝을 지나면 꺼지고 0 이하를 낸다 (1203_2111 마지막 출구)
        m = manager()
        m.on_course(5.0, 0.0)
        m.on_course(-0.2, 0.1)
        assert m.exit_zone(0.1) is True


class TestModeAtTheExit:

    def test_enters_lane_at_exit_with_walls_visible(self):
        m = manager()
        _, t = run(m, 10.0, 3)                                 # 덕트 가운데: 출구 아님
        assert m.fsm.mode == Mode.WALL
        out, _ = run(m, 1.0, m.p.n_lane_zone, t)
        assert out.mode == Mode.LANE

    def test_markers_inside_the_duct_do_not_switch(self):
        m = manager()
        no_walls = Observation(False, False, False, False, True)   # 마커가 차선으로, 벽이 잠깐 안 보임
        out, _ = run(m, 8.0, 60, obs=no_walls)
        assert out.mode == Mode.WALL

    def test_without_course_it_waits_for_both_walls_to_go(self):
        m = manager()
        out, _ = run(m, np.nan, 60)
        assert out.mode == Mode.WALL

    def test_duct_entry_disarms_the_old_exit_value(self):
        # LANE → WALL(덕트 입구) 직후 코스 기억이 아직 0 이하를 내도 다시 LANE 으로 튀지 않는다
        m = manager()
        _, t = run(m, 10.0, 1)
        _, t = run(m, 1.0, m.p.n_lane_zone, t)
        assert m.fsm.mode == Mode.LANE
        _, t = run(m, -0.1, 3, t, obs=Observation(False, False, False, True, True))   # 덕트를 빠져나옴
        _, t = run(m, -0.1, m.p.n_walls, t, obs=Observation(False, False, True, True, False))
        assert m.fsm.mode == Mode.WALL
        out, _ = run(m, -0.1, 30, t)
        assert out.mode == Mode.WALL


class TestBlend:

    def test_blend_command_moves_by_weight(self):
        steer, speed = blend_command(0.0, 2.0, np.radians(-10), 1.0, 0.5, np.radians(12))
        assert steer == pytest.approx(np.radians(-5)) and speed == 1.0

    def test_blend_command_refuses_opposite_answers(self):
        steer, speed = blend_command(np.radians(8), 2.0, np.radians(-8), 1.0, 0.5, np.radians(12))
        assert steer == pytest.approx(np.radians(8)) and speed == 2.0

    def test_wall_output_leans_to_lane_as_evidence_grows(self):
        m = manager()
        _, t = run(m, 10.0, 1)
        steers = []
        for _ in range(m.p.n_lane_zone):
            out, t = run(m, 1.0, 1, t)
            steers.append(np.degrees(out.steer))
        # n_lane_zone 3: WALL 1/3, WALL 2/3, 그리고 LANE (−10°). 조향이 계단 없이 이어진다
        assert steers == pytest.approx([-10 / 3, -20 / 3, -10.0], abs=0.01)

    def test_no_blend_without_course_memory(self):
        m = manager()
        out, _ = run(m, np.nan, 5, wall=(0.0, 1.2))
        assert out.mode == Mode.WALL and out.steer == 0.0 and out.speed == 1.2

    def test_blend_can_be_turned_off(self):
        m = manager(blend_enable=False)
        _, t = run(m, 10.0, 1)
        out, _ = run(m, 1.0, 1, t)
        assert out.mode == Mode.WALL and out.steer == 0.0
