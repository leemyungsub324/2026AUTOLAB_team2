"""GB_TRACK ↔ REACTIVE 선택 (core/race.py) 과 manager 연결."""
from unittest import mock

import numpy as np
import pytest

from mode_manager.core.fsm import Mode, Observation
from mode_manager.core.manager import ModeManager
from mode_manager.core.race import GlobalSelector, gb_problem
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, corridor, raycast

ANGLES = beam_angles()
SCAN = raycast(ANGLES, corridor(1.2))
CLEAR = Observation(False, False, True, True, False)
OBSERVE = 'mode_manager.core.manager.observe'
GOOD = (True, 0.05, float('nan'), False)


def p(**kw):
    return make_params(use_global_path=True, **kw)


class TestProblem:

    @pytest.mark.parametrize('quality, status, expect', [
        (0.9, GOOD, ''),
        (0.2, GOOD, '측위'),
        (float('nan'), GOOD, '측위'),
        (0.9, None, '상태 없음'),
        (0.9, (False, 0.0, float('nan'), False), '상태 없음'),
        (0.9, (True, 0.5, float('nan'), False), '횡오차'),
        (0.9, (True, 0.0, 0.8, False), '카메라'),
        (0.9, (True, 0.0, 0.1, False), ''),
        (0.9, (True, 0.0, float('nan'), True), '장애물'),
    ])
    def test_conditions(self, quality, status, expect):
        reason = gb_problem(1.0, quality, 1.0, status, 1.0, p())
        assert (expect in reason) if expect else reason == ''

    def test_stale_inputs_are_problems(self):
        params = p(status_timeout_s=0.25)
        assert gb_problem(1.0, 0.9, 0.5, GOOD, 1.0, params)
        assert gb_problem(1.0, 0.9, 1.0, GOOD, 0.5, params)


class TestSelector:

    def test_hysteresis(self):
        s = GlobalSelector(n_enter=3, n_exit=2)
        assert not s.update('') and not s.update('') and s.update('')
        assert s.update('횡오차') and not s.update('횡오차')
        assert s.reason == '횡오차'

    def test_one_good_frame_does_not_reset_into_gb(self):
        s = GlobalSelector(n_enter=3, n_exit=2)
        s.update(''), s.update(''), s.update('x'), s.update('')
        assert not s.active


class TestManager:

    def drive(self, m, t, quality=0.9, status=GOOD):
        m.on_loc_quality(quality, t)
        m.on_track_status(*status, t)
        for source in (Mode.WALL, Mode.GB_TRACK):
            m.on_command(source, 0.1 if source == Mode.GB_TRACK else -0.1, 1.0, t)
        with mock.patch(OBSERVE, return_value=CLEAR):
            m.on_scan(SCAN, ANGLES, t)
        return m.output(t)

    def manager(self, **kw):
        return ModeManager(p(n_gb_enter=3, n_gb_exit=2, min_speed=0.0, max_accel=np.inf,
                             max_decel=np.inf, transition_s=0.0, **kw))

    def test_switches_to_gb_track_and_uses_its_command(self):
        m = self.manager()
        outs = [self.drive(m, 0.05 * i) for i in range(4)]
        assert [o.mode for o in outs] == [Mode.WALL, Mode.WALL, Mode.GB_TRACK, Mode.GB_TRACK]
        assert outs[-1].steer == pytest.approx(0.1)

    def test_falls_back_to_reactive_on_bad_localization(self):
        m = self.manager()
        for i in range(4):
            self.drive(m, 0.05 * i)
        self.drive(m, 0.2, quality=0.1)
        assert self.drive(m, 0.25, quality=0.1).mode == Mode.WALL

    def test_only_selected_source_triggers_publish(self):
        m = self.manager()
        for i in range(4):
            self.drive(m, 0.05 * i)
        assert m.on_command(Mode.GB_TRACK, 0.0, 1.0, 0.3)
        assert not m.on_command(Mode.WALL, 0.0, 1.0, 0.3)

    def test_disabled_never_uses_gb_track(self):
        m = ModeManager(make_params(min_speed=0.0, max_accel=np.inf, max_decel=np.inf))
        assert all(self.drive(m, 0.05 * i).mode == Mode.WALL for i in range(10))

    def test_aeb_still_wins(self):
        m = self.manager()
        for i in range(4):
            self.drive(m, 0.05 * i)
        m.aeb.active = True
        assert m.output(0.3).mode == Mode.STOP

    def test_forced_gb_track(self):
        m = ModeManager(p(force_mode='GB_TRACK', min_speed=0.0, max_accel=np.inf, max_decel=np.inf))
        m.on_command(Mode.GB_TRACK, 0.2, 1.0, 0.0)
        m.on_scan(SCAN, ANGLES, 0.0)
        assert m.output(0.0).mode == Mode.GB_TRACK
