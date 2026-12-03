"""sim_watch 의 랩·멈춤 판정 테스트. ROS 없이 돈다."""
import math

import pytest

from sim_watch.record import Gate, LapCounter, RunRecord, StuckDetector, StuckEvent

# autolab 트랙 시작 자세: 오른쪽 덕트 통로에서 위(+y)를 본다
START = Gate(x=4.70, y=-1.50, theta=math.pi / 2, half_width=1.0)


def square_lap(gate, side=4.0, step=0.1):
    """출발선에서 +y 로 출발해 반시계로 도는 사각 경로 점들. 마지막에 출발선을 다시 넘는다."""
    x0, y0 = gate.x, gate.y
    corners = [(x0, y0), (x0, y0 + side / 2), (x0 - side, y0 + side / 2),
               (x0 - side, y0 - side / 2), (x0, y0 - side / 2), (x0, y0 + 0.3)]
    points = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        n = max(int(math.hypot(bx - ax, by - ay) / step), 1)
        points += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n)]
    return points + [corners[-1]]


class TestGate:
    def test_forward_crossing_counts(self):
        assert START.crossed((4.70, -1.6), (4.70, -1.4))

    def test_backward_crossing_does_not_count(self):
        assert not START.crossed((4.70, -1.4), (4.70, -1.6))

    def test_crossing_outside_the_gate_width_does_not_count(self):
        # 같은 직선 위지만 트랙 반대편(왼쪽 통로)을 지나는 경우
        assert not START.crossed((4.70 - 3.0, -1.6), (4.70 - 3.0, -1.4))

    def test_starting_on_the_line_is_not_a_crossing(self):
        assert not START.crossed((4.70, -1.50), (4.70, -1.40))


class TestLapCounter:
    def test_one_square_lap_after_reset(self):
        laps = LapCounter(START, min_lap_dist=10.0)
        laps.reset(0.0)
        result = [laps.update(0.1 * i, x, y) for i, (x, y) in enumerate(square_lap(START))]
        done = [r for r in result if r is not None]
        assert len(done) == 1
        # 2 + 4 + 4 + 4 + 2 m 를 0.1 s 에 0.1 m 씩 달려 출발선에 돌아온다
        assert done[0] == pytest.approx(16.0, abs=0.11)

    def test_wobbling_on_the_line_is_not_a_lap(self):
        laps = LapCounter(START, min_lap_dist=10.0)
        laps.reset(0.0)
        for i, y in enumerate([-1.45, -1.55, -1.45, -1.55, -1.45]):
            assert laps.update(float(i), 4.70, y) is None
        assert laps.laps == []

    def test_without_reset_timing_starts_at_first_crossing(self):
        laps = LapCounter(START, min_lap_dist=10.0)
        path = square_lap(START)
        # 출발선 바로 뒤에서 시작: 첫 통과는 기준점만 잡는다
        assert laps.update(0.0, 4.70, -1.7) is None
        assert laps.update(1.0, 4.70, -1.3) is None
        assert laps.laps == []
        result = [laps.update(2.0 + 0.1 * i, x, y) for i, (x, y) in enumerate(path[3:])]
        assert sum(r is not None for r in result) == 1

    def test_reset_after_teleport_does_not_add_distance(self):
        laps = LapCounter(START, min_lap_dist=10.0)
        laps.reset(0.0)
        laps.update(0.0, 0.0, 0.0)
        laps.update(1.0, 0.0, 1.0)
        laps.reset(2.0)  # 순간이동: 이동 거리가 쌓이면 안 된다
        laps.update(2.0, 4.70, -1.6)
        assert laps.update(2.1, 4.70, -1.4) is None


class TestStuckDetector:
    def test_fires_once_after_stuck_time(self):
        d = StuckDetector(stuck_s=3.0, speed_eps=0.05)
        fired = [d.update(t * 0.5, 0.0) for t in range(12)]
        assert fired.count(True) == 1
        assert fired.index(True) == 6  # t = 3.0 s

    def test_moving_resets_the_timer(self):
        d = StuckDetector(stuck_s=3.0, speed_eps=0.05)
        for t in (0.0, 1.0, 2.0):
            d.update(t, 0.0)
        d.update(2.5, 0.5)
        assert not d.update(4.0, 0.0)  # 2.5 s 에 움직였으니 여기서 다시 잰다
        assert not d.update(6.5, 0.0)
        assert d.update(7.0, 0.0)

    def test_fires_again_after_moving(self):
        d = StuckDetector(stuck_s=1.0, speed_eps=0.05)
        assert d.update(0.0, 0.0) is False
        assert d.update(1.0, 0.0) is True
        d.update(2.0, 1.0)
        d.update(3.0, 0.0)
        assert d.update(4.0, 0.0) is True


def test_summary_lists_laps_and_stucks():
    rec = RunRecord(laps=[42.0, 40.5], duration=90.0, max_speed=1.2)
    rec.add_mode_time('WALL', 60.0)
    rec.add_mode_time('LANE', 30.0)
    rec.stucks.append(StuckEvent(12.0, 5.3, 0.93, 81.0, 'WALL', 'STOP: aeb'))
    text = '\n'.join(rec.summary())
    assert '랩 2회' in text and '40.5' in text
    assert 'WALL 67%' in text and 'LANE 33%' in text
    assert '멈춤 1회' in text and 'STOP: aeb' in text
