"""실차 bag 재생: 덕트 출구에서 LANE 이 더 빨리, 덕트 안 노란 마커에는 안 넘어가는지 (12/8).

data/samples/1203_2108, 1203_2111 의 fsm_trace.npz (scripts/extract_fsm_trace.py). 스캔 한 장마다
observe() 결과, 차선 valid, 덕트 끝까지 남은 거리(/dwa_state 의 s 로 계산), 녹화 당시 /mode 가 있다.
녹화 당시 규칙은 "차선 + 양쪽 벽 없음 5장". 덕트 안 차선 오검출(덕트 위치 표시용 노란 5 cm 테이프)이 14~18 % 였다.

열린 고리 재생이다: 새 규칙이 LANE 으로 먼저 넘어가도 녹화된 차는 WALL 로 계속 달린 기록이다.
그래서 "새 규칙이 처음 LANE 이 되는 시각"만 본다.
"""
import pathlib
from unittest import mock

import numpy as np
import pytest

from mode_manager.core.fsm import Observation
from mode_manager.core.manager import ModeManager
from mode_manager_test_params import make_params

SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'
BAGS = ['1203_2108', '1203_2111']
OBSERVE = 'mode_manager.core.manager.observe'
# 이 bag 은 TEA 20 Hz 때 것이다. safe.yaml 의 n_* 는 30 Hz 기준이라 시간이 같게 20 Hz 값으로 돌린다.
N_20HZ = {'n_obstacle': 3, 'n_clear': 5, 'n_lane': 5, 'n_walls': 5, 'n_lane_lost': 15, 'n_lane_zone': 2}
EARLY_LIMIT_S = 1.5   # 실제 전환보다 이만큼 넘게 이르면 덕트 안 오진입으로 본다


def load(bag):
    with np.load(SAMPLES / bag / 'fsm_trace.npz') as z:
        return {k: z[k] for k in z.files}


def replay(trace, use_course=True):
    """trace 를 ModeManager 에 넣고 스캔마다의 FSM 모드를 돌려준다."""
    m = ModeManager(make_params(**N_20HZ))
    modes = []
    for i, t in enumerate(trace['t']):
        obs = Observation(*(bool(trace[k][i]) for k in (
            'obstacle_ahead', 'obstacle_alongside', 'left_wall', 'right_wall', 'lane_valid', 'walls_ahead')))
        m.on_lane(obs.lane_valid, t)
        if use_course:
            m.on_course(float(trace['remaining'][i]), t)
        with mock.patch(OBSERVE, return_value=obs):
            m.on_scan(np.ones(3), np.zeros(3), t)
        modes.append(m.fsm.mode)
    return np.array([x.value for x in modes])


def lane_entries(t, modes):
    return [t[i] for i in range(1, len(modes)) if modes[i] == 'LANE' and modes[i - 1] != 'LANE']


def recorded(trace):
    names = trace['modes'][trace['recorded_mode'].astype(int)]
    entries = lane_entries(trace['t'], names)
    return entries[1:]   # 첫 전환은 덕트 안에서 출발해 코스 기억이 시작 전이다 (출구를 모른다)


@pytest.mark.parametrize('bag', BAGS)
def test_course_memory_enters_lane_earlier_at_each_exit(bag):
    trace = load(bag)
    t, mine = trace['t'], replay(trace)
    for t_rec in recorded(trace):
        new = [x for x in lane_entries(t, mine) if t_rec - EARLY_LIMIT_S - 20 < x <= t_rec + 0.05]
        assert new, f'{t_rec - t[0]:.1f} s 출구에서 LANE 이 안 됐다'
        assert t_rec - EARLY_LIMIT_S <= new[-1] <= t_rec + 0.05, f'{t_rec - t[0]:.1f} s: {new[-1] - t_rec:+.2f} s'


@pytest.mark.parametrize('bag', BAGS)
def test_no_lane_inside_the_duct(bag):
    # 덕트 안 = 녹화 당시 WALL/GAP 이고, 녹화된 출구 전환보다 EARLY_LIMIT_S 넘게 이른 때
    trace = load(bag)
    t, mine = trace['t'], replay(trace)
    names = trace['modes'][trace['recorded_mode'].astype(int)]
    exits = lane_entries(t, names)
    for x in lane_entries(t, mine):
        if names[np.searchsorted(t, x)] == 'LANE':
            continue
        nxt = [e for e in exits if e >= x]
        assert nxt and nxt[0] - x <= EARLY_LIMIT_S, f'{x - t[0]:.1f} s 에 덕트 안에서 LANE'


@pytest.mark.parametrize('bag', BAGS)
def test_markers_would_fool_lane_only_rule(bag):
    # 이 bag 에 정말 덕트 안 오검출이 있다는 확인. 벽 조건도 출구 조건도 없이 차선만 보면 덕트 안에서 넘어간다
    trace = load(bag)
    lane = trace['lane_valid'].astype(bool)
    run = np.convolve(lane, np.ones(N_20HZ['n_lane_zone']), 'valid') >= N_20HZ['n_lane_zone']
    inside = np.isfinite(trace['remaining'][1:]) & (trace['remaining'][1:] > 4.0)
    assert np.sum(run & inside) > 10


@pytest.mark.parametrize('bag', BAGS)
def test_without_course_memory_behaves_like_before(bag):
    # /course_remaining 이 없으면(시뮬, wall_gap) 예전 규칙 그대로다: 녹화 당시와 같은 때 LANE
    trace = load(bag)
    t, mine = trace['t'], replay(trace, use_course=False)
    names = trace['modes'][trace['recorded_mode'].astype(int)]
    rec = lane_entries(t, names)
    new = lane_entries(t, mine)
    assert len(new) == len(rec)
    assert np.abs(np.array(new) - np.array(rec)).max() < 0.2
