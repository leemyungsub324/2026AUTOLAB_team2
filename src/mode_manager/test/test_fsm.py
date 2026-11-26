"""모드 전환 규칙 테스트 (feat/reactive: WALL ↔ GAP, /scan_int 가 끊기면 LANE 백업)."""
import pytest

from mode_manager.core.fsm import Mode, ModeFSM, Observation

N = 3


def make_fsm(initial):
    return ModeFSM(initial, n_obstacle=N, n_clear=N, n_grid_lost=N, n_grid_back=N)


def obs(ahead=False, alongside=False, grid=True):
    return Observation(ahead, alongside, grid)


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


class TestLaneIsOnlyABackup:

    def test_wall_mode_never_goes_to_lane_while_grid_is_alive(self):
        # 차선 구간도 WALL 로 달린다. 테이프가 /scan_int 의 벽이다.
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(), N * 5) == Mode.WALL

    @pytest.mark.parametrize('start', [Mode.WALL, Mode.GAP])
    def test_grid_lost_goes_to_lane(self, start):
        fsm = make_fsm(start)
        assert feed(fsm, obs(grid=False), N - 1) == start
        assert fsm.step(obs(grid=False)) == Mode.LANE

    def test_grid_lost_wins_over_an_obstacle(self):
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(ahead=True, grid=False), N) == Mode.LANE

    def test_back_to_wall_when_grid_returns(self):
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(grid=True), N) == Mode.WALL

    def test_lane_mode_ignores_obstacles(self):
        # 백업 중에는 GAP 으로 가지 않는다 (GAP 도 /scan_int 를 쓴다). 위험하면 AEB가 멈춘다.
        fsm = make_fsm(Mode.LANE)
        assert feed(fsm, obs(ahead=True, grid=False), N * 5) == Mode.LANE


def test_counter_resets_after_a_transition():
    fsm = make_fsm(Mode.WALL)
    feed(fsm, obs(ahead=True), N)
    assert fsm.mode == Mode.GAP
    feed(fsm, obs(), N)
    assert fsm.mode == Mode.WALL
    assert feed(fsm, obs(ahead=True), N - 1) == Mode.WALL


def test_full_lap_order():
    """한 바퀴: WALL → GAP → WALL. 차선 구간도 WALL 이다."""
    fsm = make_fsm(Mode.WALL)
    assert feed(fsm, obs(ahead=True), N) == Mode.GAP
    assert feed(fsm, obs(alongside=True), N) == Mode.GAP
    assert feed(fsm, obs(), N) == Mode.WALL
    assert feed(fsm, obs(), N * 10) == Mode.WALL


class TestGapOnly:
    """use_wall=False: GAP 하나로 달리고, /scan_int 가 끊기면 LANE 백업."""

    def fsm(self, initial=Mode.GAP):
        return ModeFSM(initial, N, N, N, N, use_wall=False)

    def test_never_goes_to_wall(self):
        fsm = self.fsm()
        assert feed(fsm, obs(ahead=True), N * 5) == Mode.GAP
        assert feed(fsm, obs(), N * 5) == Mode.GAP

    def test_lane_backup_and_back(self):
        fsm = self.fsm()
        assert feed(fsm, obs(grid=False), N) == Mode.LANE
        assert feed(fsm, obs(grid=True), N) == Mode.GAP
