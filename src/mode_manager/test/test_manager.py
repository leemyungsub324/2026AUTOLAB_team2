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
CLEAR_OBS = Observation(False, False, True)
OBSTACLE_OBS = Observation(True, False, True)

OBSERVE = 'mode_manager.core.manager.observe'


# 속도 변화율 제한은 TestSpeedLimits 에서만 본다. 나머지 테스트는 제한을 끄고 판단 로직만 본다.
NO_RAMP = {'min_speed': 0.0, 'max_accel': np.inf, 'max_decel': np.inf}


def manager_with(**overrides):
    # 이 파일은 WALL ↔ GAP 전환을 본다. GAP 단일 체제는 test_fsm.py 의 TestGapOnly
    return ModeManager(make_params(**{**NO_RAMP, 'use_wall': True, **overrides}))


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

    def test_stale_scan_int_counts_as_dead_grid(self):
        manager = manager_with(grid_timeout_s=0.25)
        manager.on_grid(0.0)
        with mock.patch(OBSERVE, return_value=CLEAR_OBS) as observe:
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.1)
            assert observe.call_args.args[2] is True
            manager.on_scan(CLEAR_SCAN, ANGLES, 1.0)
            assert observe.call_args.args[2] is False

    def test_dead_grid_switches_to_the_lane_backup(self):
        manager = manager_with(n_grid_lost=2)
        manager.on_command(Mode.LANE, 0.1, 0.5, 0.1)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)     # /scan_int 가 한 번도 안 왔다
        with mock.patch(OBSERVE, return_value=Observation(False, False, False)):
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.05)
            manager.on_scan(CLEAR_SCAN, ANGLES, 0.1)
        assert manager.output(0.1).mode == Mode.LANE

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


class TestGapOnlyManager:

    def test_auto_starts_in_gap(self):
        assert ModeManager(make_params(use_wall=False, initial_mode='WALL')).fsm.mode == Mode.GAP

    def test_forced_wall_is_kept_for_testing(self):
        assert ModeManager(make_params(use_wall=False, force_mode='WALL')).fsm.mode == Mode.WALL


class TestLaneMonitor:
    """차선 감시: 조향은 그대로, 속도 상한만. STOP 은 만들지 않는다."""

    LASER = (0.27, 0.0)
    GRID_ANGLES = beam_angles(360.0)
    GRID = raycast(GRID_ANGLES, corridor(1.2))   # /scan_int: 폭 1.2 m 통로 가운데 (laser frame)
    MODEL_XS = np.array([1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5])

    def drive(self, enable=True, model_y=0.3, frames=20, mode='GAP', laser=LASER, **overrides):
        """GAP 이 (0.1 rad, 1.2 m/s) 를 내는 동안 /scan_int 와 모델을 frames 번 넣고 Output 목록을 돌려준다."""
        manager = forced(mode, monitor_enable=enable, **overrides)
        manager.laser_xy = laser
        outs = []
        for i in range(frames):
            t = i * 0.05
            manager.on_scan(CLEAR_SCAN, ANGLES, t)
            if model_y is not None:
                manager.on_lane_model(self.MODEL_XS, np.full(7, model_y), t)
            manager.on_grid(t, self.GRID, self.GRID_ANGLES)
            manager.on_command(Mode[mode], 0.1, 1.2, t)
            outs.append(manager.output(t))
        return manager, outs

    def test_disabled_output_is_exactly_the_same_as_before(self):
        _, with_inputs = self.drive(enable=False, model_y=0.5)
        manager = forced('GAP', monitor_enable=False)
        before = []
        for i in range(20):
            t = i * 0.05
            manager.on_scan(CLEAR_SCAN, ANGLES, t)
            manager.on_grid(t)                     # 예전 노드: /scan_int 는 시각만
            manager.on_command(Mode.GAP, 0.1, 1.2, t)
            before.append(manager.output(t))
        assert with_inputs == before

    def test_disabled_does_not_compute(self):
        manager, _ = self.drive(enable=False, model_y=0.5)
        assert np.isnan(manager.lane_dev) and not manager.capped

    def test_agreeing_model_does_not_cap(self):
        manager, outs = self.drive(model_y=0.0)
        assert manager.lane_dev == pytest.approx(0.0, abs=0.01)
        assert outs[-1].speed == pytest.approx(1.2)

    def test_disagreeing_model_caps_speed_but_not_steering(self):
        p = make_params()
        manager, outs = self.drive(model_y=0.3)
        assert manager.capped
        assert manager.lane_dev == pytest.approx(0.3, abs=0.01)
        assert outs[-1].speed <= p.monitor_speed_cap
        assert outs[-1].steer == pytest.approx(0.1)
        assert outs[-1].mode == Mode.GAP

    def test_cap_waits_for_n_bad_frames(self):
        p = make_params()
        _, outs = self.drive(model_y=0.3)
        assert outs[p.n_monitor_bad - 2].speed == pytest.approx(1.2)
        assert outs[p.n_monitor_bad - 1].speed <= p.monitor_speed_cap

    def test_cap_goes_through_the_speed_ramp(self):
        # 상한은 max_speed 클립 뒤, limit_speed 앞에 들어간다. 감속도 max_decel 을 따른다.
        manager, outs = self.drive(model_y=0.3, max_decel=2.0)
        speeds = [o.speed for o in outs]
        assert all(b >= a - 2.0 * 0.05 - 1e-9 for a, b in zip(speeds, speeds[1:]))
        assert speeds[-1] == pytest.approx(make_params().monitor_speed_cap)

    def test_missing_model_is_nan_and_does_nothing(self):
        manager, outs = self.drive(model_y=None)
        assert np.isnan(manager.lane_dev) and not manager.capped
        assert outs[-1].speed == pytest.approx(1.2)

    def test_stale_model_is_not_compared(self):
        manager = forced('GAP', monitor_enable=True)
        manager.laser_xy = self.LASER
        manager.on_lane_model(self.MODEL_XS, np.full(7, 0.3), 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 1.0)
        manager.on_grid(1.0, self.GRID, self.GRID_ANGLES)
        assert np.isnan(manager.lane_dev)

    def test_no_tf_yet_is_nan(self):
        manager, _ = self.drive(laser=None)
        assert np.isnan(manager.lane_dev) and not manager.capped

    def test_obstacle_suppresses_the_monitor(self):
        # 장애물을 피하는 동안에는 통로 가운데와 차선 가운데가 원래 다르다.
        with mock.patch(OBSERVE, return_value=Observation(True, False, True)):
            manager, outs = self.drive(model_y=0.3)
        assert not manager.capped and outs[-1].speed == pytest.approx(1.2)

    def test_forced_mode_observe_error_does_not_stop_the_car(self):
        with mock.patch(OBSERVE, side_effect=ValueError('bug')):
            manager, outs = self.drive(model_y=0.3)
        assert outs[-1].mode == Mode.GAP and outs[-1].speed == pytest.approx(1.2)
        assert not manager.capped   # 장애물 판단을 못 하면 감시도 멈춘다

    def test_auto_mode_also_caps(self):
        manager = manager_with(use_wall=False, monitor_enable=True)
        manager.laser_xy = self.LASER
        for i in range(20):
            t = i * 0.05
            manager.on_scan(CLEAR_SCAN, ANGLES, t)
            manager.on_lane_model(self.MODEL_XS, np.full(7, 0.3), t)
            manager.on_grid(t, self.GRID, self.GRID_ANGLES)
            manager.on_command(Mode.GAP, 0.1, 1.2, t)
            out = manager.output(t)
        assert out.mode == Mode.GAP and out.speed <= make_params().monitor_speed_cap

    @pytest.mark.parametrize('model_y', [None, 0.0, 0.3, 5.0, np.nan])
    def test_monitor_never_makes_stop(self, model_y):
        _, outs = self.drive(model_y=model_y, frames=60)
        assert all(o.mode != Mode.STOP and o.speed > 0.0 for o in outs)

    def test_monitor_bug_never_makes_stop(self):
        with mock.patch('mode_manager.core.manager.monitor_deviation',
                        side_effect=RuntimeError('bug')):
            manager, outs = self.drive(model_y=0.3)
        assert all(o.mode != Mode.STOP for o in outs)
        assert 'bug' in manager.monitor_error and np.isnan(manager.lane_dev)
