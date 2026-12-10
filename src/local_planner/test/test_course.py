"""코스 기억(core/course.py) 테스트. 파라미터는 safe.yaml 의 dwa_planner 값을 그대로 쓴다."""
from dataclasses import fields, replace
import pathlib

import numpy as np
import pytest
import yaml

from local_planner.core.course import (
    CourseParams, CourseState, corridor_pose, course_corner_ahead, course_from_legs, course_goal, course_remaining,
    course_reset, course_step)

LEGS = [[6.5, 90, 1.05], [8.0, 90, 1.2], [6.5, 0, 1.2]]
REPO = pathlib.Path(__file__).parents[3]
SAFE = yaml.safe_load((REPO / 'src' / 'bringup' / 'config' / 'safe.yaml').read_text())['dwa_planner']['ros__parameters']
P = CourseParams(**{f.name: SAFE[f.name] for f in fields(CourseParams)})
P_LEARN = replace(P, learn_scale=0.5)


def drive(state, course, ds_list, dyaw_list, scale=1.0, p=P):
    for ds, dy in zip(ds_list, dyaw_list):
        state = course_step(state, course, ds * scale, dy, None, p)
    return state


def test_legs_make_polyline():
    c = course_from_legs(LEGS)
    assert c.points[1] == pytest.approx([6.5, 0.0])
    assert c.points[2] == pytest.approx([6.5, 8.0])
    assert c.length == pytest.approx(21.0)


def test_goal_straight_ahead_on_first_leg():
    c = course_from_legs(LEGS)
    g = course_goal(course_reset(c), c, P)
    assert g == pytest.approx([P.look, 0.0])


def test_goal_turns_left_before_left_corner():
    c = course_from_legs(LEGS)
    s = drive(course_reset(c), c, [0.05] * 100, [0.0] * 100)   # 5 m 감
    g = course_goal(s, c, P)
    assert g[1] > 0.5  # 코너 1.5 m 앞: goal 이 왼쪽으로 꺾인 다음 통로 쪽


@pytest.mark.parametrize('scale', [0.85, 1.15])
def test_corner_resyncs_odom_scale_error(scale):
    # odom 거리가 15 % 틀려도, 실제로 90° 꺾으면 코너 위치로 다시 맞는다.
    c = course_from_legs(LEGS)
    ds = [0.05] * 130                       # 실제 6.5 m 직진
    turn = [np.radians(90) / 20] * 20        # 그 뒤 실제로 왼쪽 90° (짧은 호)
    s = drive(course_reset(c), c, ds + [0.05] * 20, [0.0] * 130 + turn, scale, P_LEARN)
    assert s.k == 2                          # 첫 코너를 지났다
    assert s.s == pytest.approx(6.5 + 1.0 * scale, abs=0.6)
    assert s.scale == pytest.approx(1.0 + 0.5 * (scale - 1.0), abs=0.05)   # 배율을 절반만큼 배웠다
    assert abs(s.psi) < np.radians(10)


def test_waits_at_corner_until_it_actually_turns():
    c = course_from_legs(LEGS)
    s = drive(course_reset(c), c, [0.05] * 160, [0.0] * 160)  # 8 m 직진, 꺾지 않음
    assert s.k == 1 and s.s <= 6.5 + P.snap_hold + 1e-9


def test_goal_stays_on_the_turning_side_while_waiting_at_corner():
    # 거리만 꼭짓점을 넘고 20° 만 꺾은 채 기다리는 중 (snap_hold). psi 는 아직 첫 구간 기준이다.
    # 예전에는 위치·방향을 다음 구간으로 계산해 goal 이 90° 돌아가 오른쪽에 찍혔다.
    c = course_from_legs(LEGS)
    waiting = CourseState(True, 6.5 + 0.2, 0.0, np.radians(20.0), 1)
    g = course_goal(waiting, c, P)
    assert g[1] > 0.5                      # 왼쪽 코너: goal 은 왼쪽
    # 꼭짓점 바로 앞(k 가 맞는 보통 상태)은 그대로다
    before = CourseState(True, 6.4, 0.0, np.radians(20.0), 1)
    assert course_goal(before, c, P)[1] > 0.5


def test_goal_at_real_right_corner_2_while_waiting():
    # 1210_1916 54.6~55.1 s, CW 코너 2 (오른쪽 -90°, 꼭짓점 s=11.7). 기다리는 동안 녹화된 goal 은 왼쪽(y +1.2~+2.0)이었다.
    cw = yaml.safe_load((REPO / 'src' / 'bringup' / 'config' / 'course_cw.yaml').read_text())
    legs = np.reshape(cw['dwa_planner']['ros__parameters']['legs'], (-1, 3)).tolist()
    c = course_from_legs(legs)
    rec = np.load(REPO / 'data' / 'samples' / '1210_1916' / 'corner2_hold.npz')
    waiting = (rec['s'] > c.s_at[2]) & (rec['k'] == 2)
    assert waiting.sum() >= 5 and np.all(rec['goal_y'][waiting] > 1.0)
    for s, d, psi in zip(rec['s'][waiting], rec['d'][waiting], rec['psi_deg'][waiting]):
        g = course_goal(CourseState(True, float(s), float(d), np.radians(psi), 2), c, P)
        assert g[1] < -0.5                 # 오른쪽 코너: goal 은 오른쪽


def test_inactive_after_end_and_before_reset():
    c = course_from_legs(LEGS)
    from local_planner.core.course import CourseState
    assert course_goal(CourseState(), c, P) is None


def test_corridor_pose_in_tilted_corridor():
    from perception.core.synth import beam_angles, corridor, raycast, to_car_frame
    a = beam_angles()
    # 후륜축이 통로 가운데에서 왼쪽 0.1 m, 통로에 대해 왼쪽으로 10° 돌아 있다
    yaw = np.radians(10)
    lx, ly = 0.27 * np.cos(yaw), 0.1 + 0.27 * np.sin(yaw)
    r = raycast(a, to_car_frame(corridor(1.1), x=lx, y=ly, yaw_deg=10))
    lateral, width, psi = corridor_pose(r, a, 0.27)
    assert lateral == pytest.approx(0.1, abs=0.02)
    assert width == pytest.approx(1.1, abs=0.02)
    assert np.degrees(psi) == pytest.approx(10, abs=1.0)


def test_corner_opening_finds_inner_wall_end():
    # 오른쪽 벽이 x = 1.0 (후륜축 기준) 에서 끝나고 오른쪽으로 통로가 열린다
    from local_planner.core.course import corner_opening
    from perception.core.synth import beam_angles, raycast
    a = beam_angles()
    lx = 0.27
    walls = np.array([[-5, 0.55, 5, 0.55],            # 왼쪽 벽 (계속)
                      [-5, -0.55, 1.0, -0.55],        # 오른쪽 벽, x = 1.0 에서 끝
                      [1.0, -0.55, 1.0, -5.0],        # 오른쪽으로 열린 통로의 가까운 벽
                      [2.2, 0.55, 2.2, -5.0]])        # 앞 벽 (통로 바깥)
    r = raycast(a, walls - np.array([lx, 0, lx, 0]))
    x_open = corner_opening(r, a, lx, -1.0, 0.55)
    assert x_open == pytest.approx(1.0, abs=0.15)
    assert corner_opening(r, a, lx, 1.0, 0.55) is None   # 왼쪽은 안 열렸다


def test_corner_fix_pulls_s_toward_measured_corner():
    from local_planner.core.course import CourseState, course_corner_fix
    from perception.core.synth import beam_angles, raycast
    c = course_from_legs([[6.5, -90, 1.1], [5.0, 0, 1.1]])   # 6.5 m 뒤 오른쪽 90°
    a = beam_angles()
    lx = 0.27
    # 참 위치: 코너 중심 1.6 m 앞 (s = 4.9). 안쪽(오른쪽) 벽은 코너 중심 0.55 m 앞에서 끝난다 → x_open ≈ 1.05
    walls = np.array([[-5, 0.55, 5, 0.55], [-5, -0.55, 1.05, -0.55], [1.05, -0.55, 1.05, -5.0],
                      [2.15, 0.55, 2.15, -5.0]])
    r = raycast(a, walls - np.array([lx, 0, lx, 0]))
    wrong = CourseState(True, 4.3, 0.0, 0.0, 1)           # odom 이 0.6 m 덜 왔다고 한다
    fixed = course_corner_fix(wrong, c, r, a, lx, replace(P, fix_gain=1.0))
    assert fixed.s == pytest.approx(4.9, abs=0.15)


def test_corner_ahead_counts_down_to_the_next_big_corner():
    c = course_from_legs(LEGS)
    st = course_reset(c)
    first = course_corner_ahead(st, c, P)
    assert first == pytest.approx(c.s_at[1])
    st = drive(st, c, [0.5] * 4, [0.0] * 4)
    assert course_corner_ahead(st, c, P) == pytest.approx(first - 2.0, abs=0.05)
    assert course_corner_ahead(replace(st, active=False), c, P) is None


class TestCourseRemaining:
    """/course_remaining 의 세 경우 (docs/interfaces.md). mode_manager 가 덕트 출구 판정에 쓴다."""

    def test_unknown_before_first_reset(self):
        # 덕트 안에서 출발하면 입구(LANE → WALL)를 못 봐서 어디인지 모른다
        assert np.isnan(course_remaining(CourseState(), course_from_legs(LEGS)))

    def test_counts_down_along_the_course(self):
        c = course_from_legs(LEGS)
        s = drive(course_reset(c), c, [0.05] * 100, [0.0] * 100)   # 5 m 감
        assert course_remaining(s, c) == pytest.approx(c.length - s.s)
        assert course_remaining(course_reset(c), c) == pytest.approx(21.0)

    def test_zero_or_less_after_the_end(self):
        # 끝을 지나면 코스 기억은 꺼지지만, "모름"이 아니라 "출구를 지났다"이다 (1203_2111 마지막 출구)
        c = course_from_legs(LEGS)
        ended = CourseState(active=False, s=c.length + 0.1)
        assert course_remaining(ended, c) <= 0.0
