"""mode_manager 판단 로직 테스트. 차가 언제 멈추고 무엇을 내보내는지를 고정한다."""
from unittest import mock

import numpy as np
import pytest

from mode_manager.core.fsm import Mode, Observation
from mode_manager.core.manager import ModeManager, limit_rate, limit_speed
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, box, corridor, raycast

ANGLES = beam_angles()
CLEAR_SCAN = raycast(ANGLES, corridor(2.0))
BLOCKED_SCAN = raycast(ANGLES, np.vstack([corridor(2.0), box(0.4, 0.0, 0.3, 0.3)]))
DEAD_SCAN = np.full(ANGLES.size, np.nan)
CLEAR_OBS = Observation(False, False, True, True, False)
OBSTACLE_OBS = Observation(True, False, True, True, False)

OBSERVE = 'mode_manager.core.manager.observe'


# 속도 변화율 제한은 TestSpeedLimits 에서만 본다. 나머지 테스트는 제한을 끄고 판단 로직만 본다.
NO_RAMP = {'min_speed': 0.0, 'max_accel': np.inf, 'max_decel': np.inf}


def manager_with(**overrides):
    return ModeManager(make_params(**{**NO_RAMP, **overrides}))


def forced(mode='WALL', **overrides):
    return manager_with(force_mode=mode, **overrides)


class TestAlwaysStopsWhenItCannotDecide:

    def test_before_first_scan(self):
        out = forced().output(0.0)
        assert out.mode == Mode.STOP and out.speed == 0.0
        assert out.reason == 'no scan'

    def test_scan_timeout(self):
        manager = forced()
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        manager.on_command(Mode.WALL, 0.0, 1.0, 1.0)
        out = manager.output(1.0)
        assert out.mode == Mode.STOP and out.reason == 'no scan'

    def test_no_command_from_selected_controller(self):
        manager = forced()
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        out = manager.output(0.0)
        assert out.mode == Mode.STOP and 'WALL' in out.reason

    def test_stale_command(self):
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 1.0)
        out = manager.output(1.0)
        assert out.mode == Mode.STOP and out.speed == 0.0

    def test_lidar_blind(self):
        manager = forced(n_blind=3)
        for i in range(3):
            manager.on_command(Mode.WALL, 0.0, 1.0, i * 0.05)
            manager.on_scan(DEAD_SCAN, ANGLES, i * 0.05)
        out = manager.output(0.1)
        assert out.mode == Mode.STOP and out.reason == 'lidar blind'

    def test_short_blind_burst_does_not_stop(self):
        # 덕트 앞에서는 빔이 한두 프레임 거의 다 빠진다. 그때마다 서면 차가 기어간다(1201_2018).
        manager = forced(n_blind=3)
        for i, scan in enumerate([DEAD_SCAN, DEAD_SCAN, CLEAR_SCAN, DEAD_SCAN, DEAD_SCAN]):
            manager.on_command(Mode.WALL, 0.0, 1.0, i * 0.05)
            manager.on_scan(scan, ANGLES, i * 0.05)
            assert manager.output(i * 0.05).mode == Mode.WALL

    def test_exception_in_observe_stops_the_car(self):
        # cluster_scan 이 아직 stub이어도 차는 달리지 않고 이유를 남겨야 한다.
        manager = manager_with()
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        with mock.patch(OBSERVE, side_effect=NotImplementedError('cluster_scan')):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        out = manager.output(0.0)
        assert out.mode == Mode.STOP and out.speed == 0.0
        assert 'cluster_scan' in out.reason

    def test_fault_clears_when_observe_recovers(self):
        manager = manager_with()
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        with mock.patch(OBSERVE, side_effect=ValueError('bug')):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        with mock.patch(OBSERVE, return_value=CLEAR_OBS):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.05)
        assert manager.output(0.05).mode == Mode.WALL


class TestSelectsOneController:

    def test_passes_the_selected_command(self):
        manager = forced('GAP')
        manager.on_command(Mode.WALL, 0.1, 0.5, 0.0)
        manager.on_command(Mode.GAP, -0.2, 0.9, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        out = manager.output(0.0)
        assert out.mode == Mode.GAP
        assert out.steer == pytest.approx(-0.2) and out.speed == pytest.approx(0.9)

    def test_speed_is_limited(self):
        manager = forced(max_speed=1.5)
        manager.on_command(Mode.WALL, 0.0, 99.0, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).speed == 1.5

    def test_reverse_is_not_allowed(self):
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, -1.0, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).speed == 0.0

    def test_steering_is_limited(self):
        manager = forced(max_steer_deg=20.0)
        manager.on_command(Mode.WALL, 1.0, 1.0, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).steer == pytest.approx(np.radians(20.0))

    def test_right_steering_has_its_own_limit(self):
        # 서보 한계(servo_max) 때문에 오른쪽은 왼쪽보다 덜 꺾인다.
        manager = forced(max_steer_deg=20.0, max_steer_right_deg=13.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        manager.on_command(Mode.WALL, -1.0, 1.0, 0.0)
        assert manager.output(0.0).steer == pytest.approx(np.radians(-13.0))
        manager.on_command(Mode.WALL, 1.0, 1.0, 0.05)
        assert manager.output(0.05).steer == pytest.approx(np.radians(20.0))

    def test_forced_mode_never_needs_clustering(self):
        # 제어기 하나만 시험할 때 다른 팀원의 stub 때문에 막히면 안 된다.
        manager = forced('LANE')
        manager.on_command(Mode.LANE, 0.0, 1.0, 0.0)
        with mock.patch(OBSERVE, side_effect=AssertionError('호출되면 안 됨')):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).mode == Mode.LANE


class TestAeb:

    def braking_manager(self, **overrides):
        manager = forced(**overrides)
        manager.on_command(Mode.WALL, 0.05, 1.0, 0.0)
        manager.on_odom(1.5, 0.0)
        return manager

    def test_engages_over_any_mode(self):
        for mode in ('WALL', 'GAP', 'LANE'):
            manager = forced(mode)
            manager.on_command(Mode(mode), 0.0, 1.0, 0.0)
            manager.on_odom(1.5, 0.0)
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.0)
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)
            out = manager.output(0.05)
            assert out.mode == Mode.STOP and out.speed == 0.0 and out.reason == 'aeb'

    def test_clear_corridor_does_not_engage(self):
        manager = self.braking_manager()
        for t in (0.0, 0.05, 0.1):
            manager.on_scan(CLEAR_SCAN, ANGLES, t)
        assert manager.output(0.1).mode == Mode.WALL

    def test_forward_odom_engages_even_with_zero_command(self):
        # 11/24 bag 에서는 전진하는데 odom 이 − 라 TTC 가 inf, AEB 가 꺼져 있었다.
        # 명령 속도는 0 으로 두고 odom(+0.5 m/s, 전진 +) 만으로 서는지 본다.
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, 0.0, 0.0)
        manager.on_odom(0.5, 0.0)
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.0)
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)
        assert manager.output(0.05).reason == 'aeb'

    def test_uses_commanded_speed_when_odom_is_lost(self):
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, 1.5, 0.0)  # odom 없음
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.0)
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)
        assert manager.output(0.05).reason == 'aeb'

    def test_stays_stopped_while_blocked_even_though_ttc_is_infinite(self):
        manager = self.braking_manager()
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.0)
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)
        manager.on_odom(0.0, 0.1)
        for t in np.arange(0.1, 5.0, 0.05):
            manager.on_odom(0.0, t)
            manager.on_command(Mode.WALL, 0.05, 1.0, t)
            manager.on_scan(BLOCKED_SCAN, ANGLES, t)
        assert manager.output(5.0).reason == 'aeb'

    def test_returns_to_previous_mode_after_release(self):
        manager = manager_with(initial_mode='GAP')
        manager.on_odom(1.5, 0.0)
        with mock.patch(OBSERVE, return_value=OBSTACLE_OBS):
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.0)
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)
            assert manager.aeb.active
            for t in np.arange(0.1, 3.0, 0.05):
                manager.on_odom(0.0, t)
                manager.on_command(Mode.GAP, 0.0, 1.0, t)
                manager.on_scan(CLEAR_SCAN, ANGLES, t)
            assert not manager.aeb.active
            assert manager.output(3.0).mode == Mode.GAP

    def test_box_beside_the_straight_path_engages_only_when_steering_toward_it(self):
        # 왼쪽 앞 박스. 직진이면 경로 밖, 왼쪽으로 꺾고 있으면 경로 위다.
        side_box = raycast(ANGLES, np.vstack([corridor(2.0), box(0.5, 0.45, 0.2, 0.2)]))
        results = {}
        for steer in (0.0, np.radians(20.0)):
            manager = forced(max_steer_deg=20.0)
            manager.on_odom(1.5, 0.0)
            manager.on_command(Mode.WALL, steer, 1.0, 0.0)
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
            manager.output(0.0)                      # 이 조향이 AEB 경로의 기준이 된다
            for t in (0.05, 0.1):
                manager.on_command(Mode.WALL, steer, 1.0, t)
                manager.on_scan(side_box, ANGLES, t)
            results[steer] = manager.output(0.1).reason
        assert results[0.0] == ''
        assert results[np.radians(20.0)] == 'aeb'

    def test_keeps_steering_while_stopped(self):
        manager = self.braking_manager()
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        steer = manager.output(0.0).steer
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)
        manager.on_scan(BLOCKED_SCAN, ANGLES, 0.1)
        assert manager.output(0.1).steer == steer != 0.0

    def test_mode_does_not_change_while_stopped(self):
        manager = manager_with(n_obstacle=1)
        manager.on_odom(1.5, 0.0)
        with mock.patch(OBSERVE, return_value=OBSTACLE_OBS) as observe:
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.0)   # AEB 첫 프레임, 아직 판단함
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.05)  # AEB 작동
            calls = observe.call_count
            manager.on_scan(BLOCKED_SCAN, ANGLES, 0.1)
            assert observe.call_count == calls


class TestModeTransitionsInManager:

    def test_auto_mode_follows_the_fsm(self):
        manager = manager_with(n_obstacle=2)
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        manager.on_command(Mode.GAP, 0.0, 1.0, 0.0)
        with mock.patch(OBSERVE, return_value=OBSTACLE_OBS):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
            assert manager.output(0.0).mode == Mode.WALL
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.05)
            assert manager.output(0.05).mode == Mode.GAP

    def test_stale_lane_state_counts_as_invalid(self):
        manager = manager_with(lane_timeout_s=0.25)
        manager.on_lane(True, 0.0)
        with mock.patch(OBSERVE, return_value=CLEAR_OBS) as observe:
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.1)
            assert observe.call_args.args[2] is True
            manager.on_scan(CLEAR_SCAN, ANGLES, 1.0)
            assert observe.call_args.args[2] is False

    def test_steering_rate_is_limited_only_right_after_a_transition(self):
        manager = manager_with(
            n_obstacle=1, transition_s=0.5, max_steer_rate_deg=90.0, max_steer_deg=30.0)
        rate = np.radians(90.0)
        target = np.radians(25.0)
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        manager.on_command(Mode.GAP, target, 1.0, 0.0)
        with mock.patch(OBSERVE, return_value=CLEAR_OBS):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).steer == 0.0

        with mock.patch(OBSERVE, return_value=OBSTACLE_OBS):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.02)
        manager.on_command(Mode.GAP, target, 1.0, 0.02)
        out = manager.output(0.02)
        assert out.mode == Mode.GAP
        assert out.steer == pytest.approx(rate * 0.02)  # 한 번에 25°로 튀지 않는다.

        with mock.patch(OBSERVE, return_value=OBSTACLE_OBS):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.6)
        manager.on_command(Mode.GAP, target, 1.0, 0.6)
        assert manager.output(0.6).steer == pytest.approx(target)  # 전환 구간이 지나면 제한 없음


def test_limit_rate():
    assert limit_rate(0.0, 1.0, 2.0, 0.1) == pytest.approx(0.2)
    assert limit_rate(0.0, -1.0, 2.0, 0.1) == pytest.approx(-0.2)
    assert limit_rate(0.0, 0.1, 2.0, 0.1) == pytest.approx(0.1)


class TestSpeedLimits:

    def ready(self, **overrides):
        limits = {'min_speed': 0.3, 'max_accel': 2.0, 'max_decel': 4.0, **overrides}
        manager = ModeManager(make_params(force_mode='WALL', **limits))
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        return manager

    def drive(self, manager, speed, now):
        manager.on_scan(CLEAR_SCAN, ANGLES, now)
        manager.on_command(Mode.WALL, 0.0, speed, now)
        return manager.output(now).speed

    def test_starts_at_min_speed_and_ramps_up(self):
        manager = self.ready()
        assert self.drive(manager, 1.0, 0.0) == pytest.approx(0.3)
        assert self.drive(manager, 1.0, 0.1) == pytest.approx(0.5)   # +2.0 m/s² × 0.1 s
        assert self.drive(manager, 1.0, 0.2) == pytest.approx(0.7)

    def test_slows_down_at_the_decel_limit(self):
        manager = self.ready(max_accel=np.inf)
        assert self.drive(manager, 1.5, 0.0) == pytest.approx(1.5)
        assert self.drive(manager, 0.5, 0.1) == pytest.approx(1.1)   # −4.0 m/s² × 0.1 s

    def test_zero_command_stops_at_once(self):
        manager = self.ready(max_accel=np.inf)
        self.drive(manager, 1.5, 0.0)
        assert self.drive(manager, 0.0, 0.1) == 0.0

    def test_ramps_up_again_after_a_stop(self):
        manager = self.ready()
        self.drive(manager, 1.0, 0.0)
        self.drive(manager, 1.0, 0.1)
        for _ in range(manager.p.n_blind):
            manager.on_scan(DEAD_SCAN, ANGLES, 0.2)
        assert manager.output(0.2).speed == 0.0
        assert self.drive(manager, 1.0, 0.3) == pytest.approx(0.3)   # 다시 min_speed 부터


def test_limit_speed():
    assert limit_speed(1.0, 0.0, 0.3, 2.0, 4.0, 0.1) == 0.0
    assert limit_speed(0.0, 0.1, 0.3, 2.0, 4.0, 0.1) == pytest.approx(0.3)
    assert limit_speed(1.0, 2.0, 0.3, 2.0, 4.0, 0.1) == pytest.approx(1.2)
    assert limit_speed(1.0, 0.4, 0.3, 2.0, 4.0, 0.1) == pytest.approx(0.6)
    assert limit_speed(1.0, 1.05, 0.3, 2.0, 4.0, 0.1) == pytest.approx(1.05)
