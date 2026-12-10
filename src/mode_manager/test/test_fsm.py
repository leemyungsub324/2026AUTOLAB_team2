"""모드 전환 규칙 테스트 (docs/mission_plan.md 3절)."""
import pytest

from mode_manager.core.fsm import Mode, ModeFSM, Observation

N = 3
N_LOST = 5  # 다른 규칙과 다르게 두어 어느 카운터가 쓰였는지 구분한다
N_ZONE = 2  # 덕트 출구 구간의 WALL → LANE


def make_fsm(initial):
    return ModeFSM(initial, n_obstacle=N, n_clear=N, n_lane=N, n_walls=N, n_lane_lost=N_LOST,
                   n_lane_zone=N_ZONE)


def obs(ahead=False, alongside=False, left=True, right=True, lane=False, mouth=False, zone=None):
    return Observation(ahead, alongside, left, right, lane, mouth, zone)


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


class TestDuctExitWithCourseMemory:
    """planner:=dwa 의 코스 기억이 덕트 끝까지 남은 거리를 알 때 (exit_zone True/False). 12/8."""

    def test_enters_lane_at_exit_while_walls_are_still_visible(self):
        # 출구 직전에는 양쪽 덕트가 아직 보인다. 예전 규칙은 벽이 사라질 때까지 기다려 우회전이 늦었다
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(left=True, right=True, lane=True, zone=True), N_ZONE) == Mode.LANE

    def test_ignores_yellow_markers_inside_the_duct(self):
        # 덕트 위치 표시용 노란 5 cm 테이프가 차선으로 잡힌다. 출구 밖이면 벽이 없어 보여도 무시한다
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(left=False, right=False, lane=True, zone=False), N * 10) == Mode.WALL

    def test_unknown_exit_falls_back_to_the_wall_rule(self):
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(left=True, right=True, lane=True, zone=None), N * 10) == Mode.WALL
        assert feed(fsm, obs(left=False, right=False, lane=True, zone=None), N) == Mode.LANE

    def test_does_not_bounce_back_to_wall_while_still_between_the_ducts(self):
        # 출구에서 벽이 보일 때 LANE 에 들어왔으니, 그 벽으로 바로 WALL 로 돌아가면 안 된다
        fsm = make_fsm(Mode.WALL)
        feed(fsm, obs(left=True, right=True, lane=True, zone=True), N_ZONE)
        assert feed(fsm, obs(left=True, right=True, lane=True, zone=True), N * 5) == Mode.LANE

    def test_next_duct_entry_still_goes_back_to_wall(self):
        fsm = make_fsm(Mode.WALL)
        feed(fsm, obs(left=True, right=True, lane=True, zone=True), N_ZONE)
        feed(fsm, obs(left=False, right=True, lane=True, zone=True), 1)   # 덕트를 빠져나옴
        assert feed(fsm, obs(left=True, right=True, lane=True, zone=True), N) == Mode.WALL

    def test_lane_count_and_needed_for_blending(self):
        fsm = make_fsm(Mode.WALL)
        fsm.step(obs(lane=True, zone=True))
        assert (fsm.lane_count, fsm.lane_needed, fsm.lane_by_zone) == (1, N_ZONE, True)
        fsm.step(obs(lane=False, zone=True))
        assert fsm.lane_count == 0


class TestPriority:
    """GAP > LANE > WALL. 아래 → 위는 근거가 차면, 위 → 아래는 WALL 반환 조건으로만."""

    def test_gap_returns_through_wall_straight_into_lane(self):
        # 차선 구간의 WALL 은 벽이 없으면 곧게 가서 트랙 밖으로 나간다. 같은 스캔에 LANE 으로 간다
        fsm = make_fsm(Mode.WALL)
        feed(fsm, obs(ahead=True), N)
        assert fsm.mode == Mode.GAP
        assert feed(fsm, obs(left=False, right=False, lane=True), N) == Mode.LANE

    def test_lane_evidence_counted_while_in_gap(self):
        fsm = make_fsm(Mode.GAP)
        feed(fsm, obs(alongside=True, left=False, right=False, lane=True), N * 2)   # 박스 옆, 차선은 보임
        assert fsm.mode == Mode.GAP
        assert feed(fsm, obs(left=False, right=False, lane=True), N) == Mode.LANE

    def test_obstacle_beats_lane_in_wall(self):
        fsm = make_fsm(Mode.WALL)
        assert feed(fsm, obs(ahead=True, left=False, right=False, lane=True), N) == Mode.GAP

    def test_lane_counter_is_cleared_when_leaving_lane(self):
        # 덕트 입구에서 WALL 로 간 뒤 지난 차선 근거로 바로 LANE 으로 돌아오면 안 된다
        fsm = make_fsm(Mode.LANE)
        feed(fsm, obs(left=True, right=True, lane=True), N)
        assert fsm.mode == Mode.WALL and fsm.lane_count == 0
