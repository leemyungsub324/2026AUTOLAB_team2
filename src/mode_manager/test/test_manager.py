"""mode_manager 판단 로직 테스트. 차가 언제 멈추고 무엇을 내보내는지를 고정한다."""
import pathlib
from unittest import mock

import numpy as np
import pytest

from mode_manager.core.fsm import Mode, Observation
from mode_manager.core.manager import ModeManager, limit_rate, limit_speed
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, box, corridor, raycast

SAMPLES = pathlib.Path(__file__).parents[3] / 'data' / 'samples'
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


def block(manager, scan=BLOCKED_SCAN, t0=0.0, dt=0.05):
    """AEB 가 걸리도록 막힌 스캔을 n_aeb_engage 장 연속으로 넣는다. 마지막 스캔 시각을 돌려준다.

    장 수는 safe.yaml 값을 따른다 (라이다 주기를 바꾸면 n_aeb_engage 도 바뀐다).
    """
    times = t0 + dt * np.arange(manager.p.n_aeb_engage)
    for t in times:
        manager.on_scan(scan, ANGLES, t)
    return float(times[-1])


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
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        manager.on_scan(DEAD_SCAN, ANGLES, 0.0)
        out = manager.output(0.0)
        assert out.mode == Mode.STOP and out.reason == 'lidar blind'

    def test_open_front_at_duct_exit_is_not_blind(self):
        # 1208_2235 20.0 s: ccw 덕트 출구. 정면 60° 유효 0 %, 옆 벽은 보여 전체 53 %.
        # 예전(정면만 보던 blind)에는 여기서 서서 다시 못 갔다. 이제는 front_empty_speed 까지만 낸다.
        ranges, angles = np.load(SAMPLES / '1208_2235' / 'scan_exit_open.npy').T
        manager = forced('LANE')
        manager.on_command(Mode.LANE, 0.0, 1.5, 0.0)
        manager.on_scan(ranges, angles, 0.0)
        out = manager.output(0.0)
        assert not manager.blind and manager.front_empty
        assert out.mode == Mode.LANE
        assert out.speed == pytest.approx(make_params().front_empty_speed)

    def test_dead_lidar_still_stops_with_wide_blind_fov(self):
        # 전체 시야가 비면(케이블·가림) 그대로 blind. 정면 ±5° (전체의 3 %) 만 살아 있어도 고장으로 본다.
        angles = ANGLES
        ranges = np.where(np.abs(angles) <= np.radians(5), 2.0, np.nan)
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
        manager.on_scan(ranges, angles, 0.0)
        assert manager.output(0.0).reason == 'lidar blind'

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

    def test_lane_has_its_own_limit(self):
        manager = forced('LANE', max_speed=2.5, lane_max_speed=1.2)
        manager.on_command(Mode.LANE, 0.0, 99.0, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).speed == pytest.approx(1.2)

    def test_lane_limit_does_not_touch_wall(self):
        manager = forced('WALL', max_speed=2.5, lane_max_speed=1.2)
        manager.on_command(Mode.WALL, 0.0, 99.0, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        assert manager.output(0.0).speed == pytest.approx(2.5)

    def test_lane_limit_cuts_without_ramp(self):
        # WALL 2.5 m/s 로 오다가 LANE 이 되면 max_decel 로 천천히 줄이지 않고 바로 상한으로 내린다.
        manager = forced('LANE', max_speed=2.5, lane_max_speed=1.2, max_decel=1.0)
        manager._last_speed = 2.5
        manager.on_command(Mode.LANE, 0.0, 2.5, 0.0)
        manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
        manager.output(0.0)
        assert manager.output(0.01).speed == pytest.approx(1.2)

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
            out = manager.output(block(manager))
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
        assert manager.output(block(manager)).reason == 'aeb'

    def test_uses_commanded_speed_when_odom_is_lost(self):
        manager = forced()
        manager.on_command(Mode.WALL, 0.0, 1.5, 0.0)  # odom 없음
        assert manager.output(block(manager)).reason == 'aeb'

    def test_stays_stopped_while_blocked_even_though_ttc_is_infinite(self):
        manager = self.braking_manager()
        t_aeb = block(manager)
        for t in np.arange(t_aeb + 0.05, 5.0, 0.05):
            manager.on_odom(0.0, t)
            manager.on_command(Mode.WALL, 0.05, 1.0, t)
            manager.on_scan(BLOCKED_SCAN, ANGLES, t)
        assert manager.output(5.0).reason == 'aeb'

    def test_returns_to_previous_mode_after_release(self):
        manager = manager_with(initial_mode='GAP')
        manager.on_odom(1.5, 0.0)
        with mock.patch(OBSERVE, return_value=OBSTACLE_OBS):
            t_aeb = block(manager)
            assert manager.aeb.active
            for t in np.arange(t_aeb + 0.05, 3.0, 0.05):
                manager.on_odom(0.0, t)
                manager.on_command(Mode.GAP, 0.0, 1.0, t)
                manager.on_scan(CLEAR_SCAN, ANGLES, t)
            assert not manager.aeb.active
            assert manager.output(3.0).mode == Mode.GAP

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


class TestRecover:
    """AEB 로 선 채 앞이 계속 막혀 있으면 짧게 후진한다 (docs/interfaces.md, core/recover.py)."""

    REAR_BLOCKED_SCAN = raycast(ANGLES, np.vstack([corridor(0.4), box(0.4, 0.0, 0.1, 0.1)]))

    def stuck(self, scan=BLOCKED_SCAN, **overrides):
        """0.05 s 간격 막힌 스캔으로 AEB 가 작동하고 그 뒤로 계속 막혀 있는 manager. (manager, 다음 시각)"""
        manager = forced(**{'recover_enable': True, **overrides})
        manager.on_command(Mode.WALL, 0.05, 1.0, 0.0)
        manager.on_odom(1.5, 0.0)
        t_aeb = block(manager, scan)
        assert manager.aeb.active
        return manager, t_aeb + 0.05

    def feed(self, manager, scan, t0, t1, odom):
        """t0 부터 t1 직전까지 0.05 s 간격으로 스캔·명령·odom 을 넣는다. 마지막 출력을 돌려준다."""
        out = None
        for t in np.arange(t0, t1, 0.05):
            manager.on_odom(odom, t)
            manager.on_command(Mode.WALL, 0.05, 1.0, t)
            manager.on_scan(scan, ANGLES, t)
            out = manager.output(t)
        return out

    def test_disabled_in_safe_yaml(self):
        manager = forced()
        assert manager.p.recover_enable is False
        manager.on_command(Mode.WALL, 0.05, 1.0, 0.0)
        manager.on_odom(1.5, 0.0)
        t_aeb = block(manager)
        out = self.feed(manager, BLOCKED_SCAN, t_aeb + 0.05, 10.0, 0.0)
        assert out.mode == Mode.STOP and out.reason == 'aeb'

    def test_waits_then_reverses_with_counter_steer(self):
        manager, t = self.stuck(recover_after_s=1.5, recover_speed=0.4, max_steer_deg=20.0)
        out = self.feed(manager, BLOCKED_SCAN, t, 1.5, 0.0)
        assert out.mode == Mode.STOP and out.reason == 'aeb'
        out = self.feed(manager, BLOCKED_SCAN, 1.5, 1.65, 0.0)
        assert out.mode == Mode.RECOVER
        assert out.speed == pytest.approx(-0.4)
        # 박스가 정면 가운데라 좌우가 같다 → 왼쪽을 빈 쪽으로 보고, 머리를 왼쪽으로 돌리려 오른쪽(−)으로 꺾는다
        assert out.steer == pytest.approx(-np.radians(20.0))
        assert out.reason == 'aeb, try 1/3'

    def test_stops_after_recover_dist_and_waits_again(self):
        manager, t = self.stuck(recover_after_s=1.5, recover_dist=0.3)
        self.feed(manager, BLOCKED_SCAN, t, t + 1.55, 0.0)
        assert manager.recover.active
        out = self.feed(manager, BLOCKED_SCAN, t + 1.55, t + 2.45, -0.4)  # 0.36 m 넘게 후진
        assert out.mode == Mode.STOP and out.reason == 'aeb'
        assert not manager.recover.active and manager.recover.tries == 1

    def test_gives_up_after_max_tries(self):
        manager, t = self.stuck(recover_max_tries=2)
        out = self.feed(manager, BLOCKED_SCAN, t, 30.0, -0.4)
        assert manager.recover.tries == 2
        assert out.mode == Mode.STOP and out.reason == 'aeb, recover failed 2/2'

    def test_rear_blocked_never_reverses(self):
        manager, t = self.stuck(scan=self.REAR_BLOCKED_SCAN)
        out = self.feed(manager, self.REAR_BLOCKED_SCAN, t, 10.0, 0.0)
        assert out.mode == Mode.STOP and manager.recover.tries == 0

    def test_lost_scan_stops_reversing(self):
        manager, t = self.stuck(recover_after_s=1.5)
        self.feed(manager, BLOCKED_SCAN, t, t + 1.55, 0.0)
        assert manager.recover.active
        out = manager.output(t + 2.45)  # 스캔이 0.9 초 끊겼다
        assert out.mode == Mode.STOP and out.reason == 'no scan' and out.speed == 0.0

    def test_reverses_even_without_controller_command(self):
        # 후진은 제어기 명령과 상관없다. 제어기 노드가 죽어도 빠져나온다.
        manager, t = self.stuck(recover_after_s=1.5)
        for now in np.arange(t, t + 1.55, 0.05):
            manager.on_odom(0.0, now)
            manager.on_scan(BLOCKED_SCAN, ANGLES, now)
        assert manager.output(t + 1.55).mode == Mode.RECOVER

    def test_returns_to_the_controller_once_clear(self):
        manager, t = self.stuck(recover_after_s=1.5, transition_s=0.5)
        self.feed(manager, BLOCKED_SCAN, t, 2.5, -0.4)  # 한 번 후진하고 끝남
        out = self.feed(manager, CLEAR_SCAN, 2.5, 4.0, 0.0)
        assert not manager.aeb.active
        assert out.mode == Mode.WALL and out.speed > 0.0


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
        manager.on_scan(DEAD_SCAN, ANGLES, 0.2)
        assert manager.output(0.2).speed == 0.0
        assert self.drive(manager, 1.0, 0.3) == pytest.approx(0.3)   # 다시 min_speed 부터


def test_limit_speed():
    assert limit_speed(1.0, 0.0, 0.3, 2.0, 4.0, 0.1) == 0.0
    assert limit_speed(0.0, 0.1, 0.3, 2.0, 4.0, 0.1) == pytest.approx(0.3)
    assert limit_speed(1.0, 2.0, 0.3, 2.0, 4.0, 0.1) == pytest.approx(1.2)
    assert limit_speed(1.0, 0.4, 0.3, 2.0, 4.0, 0.1) == pytest.approx(0.6)
    assert limit_speed(1.0, 1.05, 0.3, 2.0, 4.0, 0.1) == pytest.approx(1.05)


class TestSpeedCapByFreePath:
    """ttc_cap_s: 지금 조향으로 갈 길이 비어 있는 거리 / ttc_cap_s 를 속도 상한으로 쓴다 (fast.yaml)."""

    # 폭 2 m 통로, 정면 3 m 에 0.3 m 박스. 박스 앞면은 LiDAR 에서 2.85 m, 차 앞끝(ttc_margin 0.15)에서 2.70 m.
    BOX_SCAN = raycast(ANGLES, np.vstack([corridor(2.0), box(3.0, 0.0, 0.3, 0.3)]))

    def drive(self, scan, steer, speed, **overrides):
        # 속도 상한만 본다. 조향 필터(steer_guard_s)는 TestSteerGuard 에서 본다
        manager = forced(max_speed=5.0, **{'steer_guard_s': 0.0, **overrides})
        manager.on_scan(scan, ANGLES, 0.0)
        manager.on_command(Mode.WALL, steer, speed, 0.0)
        return manager.output(0.0)

    def test_safe_yaml_keeps_it_off(self):
        assert make_params().ttc_cap_s == 0.0
        assert self.drive(self.BOX_SCAN, 0.0, 4.0).speed == pytest.approx(4.0)

    def test_box_ahead_caps_speed_to_free_distance(self):
        out = self.drive(self.BOX_SCAN, 0.0, 4.0, ttc_cap_s=1.2)
        assert out.mode == Mode.WALL
        assert out.speed == pytest.approx(2.70 / 1.2, abs=0.05)

    def test_empty_path_is_not_capped(self):
        assert self.drive(CLEAR_SCAN, 0.0, 4.0, ttc_cap_s=1.2).speed == pytest.approx(4.0)

    def test_cap_follows_the_steering_not_the_front(self):
        # 폭 4 m 통로, 정면 2 m 박스. 오른쪽 8° 원호는 박스 옆 (y ≈ -0.9 m) 을 지나서 박스로 줄이지 않는다
        scan = raycast(ANGLES, np.vstack([corridor(4.0), box(2.0, 0.0, 0.3, 0.3)]))
        straight = self.drive(scan, 0.0, 4.0, ttc_cap_s=1.2).speed
        turning = self.drive(scan, np.radians(-8.0), 4.0, ttc_cap_s=1.2).speed
        assert straight == pytest.approx(1.70 / 1.2, abs=0.05)
        assert turning > straight + 0.5


class TestStuckWithoutAeb:
    """1210_1739 26~42 s: 두 번째 코너에서 DWA 가 벽에 붙어(정면 0.13 m) valid=false → wall_follow 0 m/s.
    서 있으니 TTC 가 무한대라 AEB 가 아니었고, 후진 복구도 없어 사람이 꺼낼 때까지 15 초 섰다."""

    SCAN = np.load(SAMPLES / '1210_1739' / 'scan_corner_stuck.npy').T

    def run(self, speed, seconds=3.0, **overrides):
        ranges, angles = self.SCAN
        manager = forced(**{'recover_enable': True, **overrides})
        outs = []
        for t in np.arange(0.0, seconds, 0.05):
            manager.on_command(Mode.WALL, 0.0, speed, t)
            manager.on_scan(ranges, angles, t)
            outs.append(manager.output(t))
        return manager, outs

    def test_controller_stop_at_a_wall_backs_up(self):
        manager, outs = self.run(0.0)
        assert not manager.aeb.active
        recover = [o for o in outs if o.mode == Mode.RECOVER]
        assert recover and all(o.speed < 0.0 for o in recover)
        assert recover[0].reason == 'stuck, try 1/3'

    def test_waits_recover_after_s_first(self):
        _, outs = self.run(0.0, seconds=make_params().recover_after_s - 0.1)
        assert all(o.mode != Mode.RECOVER for o in outs)

    def test_moving_command_is_not_stuck(self):
        _, outs = self.run(1.0)
        assert all(o.mode != Mode.RECOVER for o in outs)

    def test_off_when_recover_is_disabled(self):
        _, outs = self.run(0.0, recover_enable=False)
        assert all(o.mode != Mode.RECOVER for o in outs)
