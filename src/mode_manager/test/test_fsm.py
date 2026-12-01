"""모드 전환 규칙 테스트 (docs/mission_plan.md 3절)."""
import pytest

from mode_manager.core.fsm import Mode, ModeFSM, Observation

N = 3


def make_fsm(initial):
    return ModeFSM(initial, n_obstacle=N, n_clear=N, n_lane=N, n_walls=N, n_lane_lost=N)


def obs(ahead=False, alongside=False, left=True, right=True, lane=False):
    return Observation(ahead, alongside, left, right, lane)


def feed(fsm, observation, times):
    for _ in range(times):
        fsm.step(observation)
    return fsm.mode


class TestWallToGap:

    def test_needs_n_consecutive_frames(self):
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(ahead=True), N - 1) == Mode.WALL
        assert fsm.step(obs(ahead=True)) == Mode.GAP

    def test_one_clean_frame_resets_the_count(self):
        fsm = make_fsm(Mode.WALL)
        feed(fsm, obs(ahead=True), N - 1)
        fsm.step(obs())
        assert feed(fsm, obs(ahead=True), N - 1) == Mode.WALL


class TestGapToWall:

    def test_returns_after_obstacle_passed(self):
        fsm = make_fsm(Mode.GAP)
        assert feed(fsm, obs(), N) == Mode.WALL

    def test_stays_while_obstacle_is_alongside(self):
        # 너무 일찍 돌아가면 옆의 박스가 벽 거리를 왜곡해 조향이 튄다.
        fsm = make_fsm(Mode.GAP)
        assert feed(fsm, obs(alongside=True), N * 5) == Mode.GAP

    def test_stays_while_obstacle_is_ahead(self):
        fsm = make_fsm(Mode.GAP)
        assert feed(fsm, obs(ahead=True), N * 5) == Mode.GAP


class TestWallToLane:

    def test_needs_both_walls_gone_and_lane_visible(self):
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(left=False, right=False, lane=True), N) == Mode.LANE

    @pytest.mark.parametrize('observation', [
        obs(left=False, right=True, lane=True),   # 한쪽 벽은 아직 있음
        obs(left=True, right=False, lane=True),
        obs(left=False, right=False, lane=False),  # 차선을 못 찾음
    ])
    def test_stays_in_wall_otherwise(self, observation):
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, observation, N * 5) == Mode.WALL


class TestLaneToWall:

    def test_needs_both_walls(self):
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(left=True, right=True, lane=True), N) == Mode.WALL

    def test_one_wall_is_not_enough(self):
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(left=True, right=False, lane=True), N * 5) == Mode.LANE

    def test_lane_mode_ignores_obstacles(self):
        # 카메라 구간에는 GAP으로 가지 않는다. 위험하면 AEB가 멈춘다.
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(ahead=True, left=False, right=False, lane=True), N * 5) == Mode.LANE


class TestLaneLost:
    """차선을 잃으면 LANE 에 남지 않는다. 남으면 lane_follow 가 명령을 끊어 STOP 에 갇힌다."""

    def test_goes_to_gap_without_walls(self):
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(left=False, right=False, lane=False), N - 1) == Mode.LANE
        assert fsm.step(obs(left=False, right=False, lane=False)) == Mode.GAP

    def test_goes_to_wall_when_both_walls_are_seen(self):
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(left=True, right=True, lane=False), N) == Mode.WALL

    def test_one_valid_frame_resets_the_count(self):
        fsm = make_fsm(Mode.LANE)
        lost = obs(left=False, right=False, lane=False)
        feed(fsm, lost, N - 1)
        fsm.step(obs(left=False, right=False, lane=True))
        assert feed(fsm, lost, N - 1) == Mode.LANE


def test_counter_resets_after_a_transition():
    fsm = make_fsm(Mode.WALL)
    feed(fsm, obs(ahead=True), N)
    assert fsm.mode == Mode.GAP
    feed(fsm, obs(), N)
    assert fsm.mode == Mode.WALL
    assert feed(fsm, obs(ahead=True), N - 1) == Mode.WALL


def test_full_lap_order():
    """한 바퀴: WALL → GAP → WALL → LANE → WALL."""
    fsm = make_fsm(Mode.WALL)
    assert feed(fsm, obs(ahead=True), N) == Mode.GAP
    assert feed(fsm, obs(alongside=True), N) == Mode.GAP
    assert feed(fsm, obs(), N) == Mode.WALL
    assert feed(fsm, obs(left=False, right=False, lane=True), N) == Mode.LANE
    assert feed(fsm, obs(left=True, right=True, lane=True), N) == Mode.WALL
