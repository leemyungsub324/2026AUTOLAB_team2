"""모드 전환 규칙 테스트 (docs/mission_plan.md 3절)."""
import pytest

from mode_manager.core.fsm import Mode, ModeFSM, Observation

N = 3
N_LOST = 5  # 다른 규칙과 다르게 두어 어느 카운터가 쓰였는지 구분한다


def make_fsm(initial):
    return ModeFSM(initial, n_obstacle=N, n_clear=N, n_lane=N, n_walls=N, n_lane_lost=N_LOST)


def obs(ahead=False, alongside=False, left=True, right=True, lane=False, mouth=False):
    return Observation(ahead, alongside, left, right, lane, mouth)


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

    def test_lost_lane_at_the_duct_mouth_goes_to_wall(self):
        # 덕트 입구: 테이프는 끝났고 파이프는 아직 옆에 안 보이고 앞 좌우에 보인다 (2026-12-02 시뮬 정지)
        fsm = make_fsm(Mode.LANE)
        mouth = obs(left=False, right=False, lane=False, mouth=True)
        assert feed(fsm, mouth, N_LOST - 1) == Mode.LANE
        assert feed(fsm, mouth, 1) == Mode.WALL

    def test_lost_lane_in_the_open_stays_in_lane(self):
        # 열린 곳에서 WALL 로 가면 곧게 트랙 밖으로 나간다. LANE 에 남아 lane_follow 가 끊기면 선다.
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(left=False, right=False, lane=False, mouth=False), N_LOST * 5) == Mode.LANE

    def test_short_lane_dropout_stays_in_lane(self):
        fsm = make_fsm(Mode.LANE)
        for _ in range(5):
            feed(fsm, obs(left=False, right=False, lane=False, mouth=True), N_LOST - 1)
            feed(fsm, obs(left=False, right=False, lane=True, mouth=True), 1)
        assert fsm.mode == Mode.LANE

    def test_the_two_rules_count_separately(self):
        # 양쪽 벽 규칙의 카운트가 차선 규칙 카운트를 덮어쓰면 안 된다
        fsm = make_fsm(Mode.LANE)
        feed(fsm, obs(left=True, right=True, lane=False, mouth=True), N - 1)   # 둘 다 N-1
        feed(fsm, obs(left=False, right=False, lane=False, mouth=True), N_LOST - N)  # 차선 규칙만 계속
        assert fsm.mode == Mode.LANE
        assert feed(fsm, obs(left=False, right=False, lane=False, mouth=True), 1) == Mode.WALL

    def test_lane_mode_ignores_obstacles(self):
        # 카메라 구간에는 GAP으로 가지 않는다. 위험하면 AEB가 멈춘다.
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(ahead=True, left=False, right=False, lane=True), N * 5) == Mode.LANE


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
