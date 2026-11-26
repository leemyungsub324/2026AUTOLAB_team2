"""명령이 오면 바로 발행하고, 끊기면 감시 타이머가 STOP 을 내는지 본다. AEB 입력 토픽도 고정한다."""
import ast
import pathlib

import numpy as np

from mode_manager.core.fsm import Mode
from mode_manager.core.manager import ModeManager
from mode_manager_test_params import make_params
from perception.core.synth import beam_angles, corridor, raycast

ANGLES = beam_angles()
CLEAR_SCAN = raycast(ANGLES, corridor(2.0))
NODE = pathlib.Path(__file__).parents[1] / 'mode_manager' / 'mode_manager_node.py'


def forced(mode='WALL', **overrides):
    limits = {'min_speed': 0.0, 'max_accel': np.inf, 'max_decel': np.inf}
    return ModeManager(make_params(force_mode=mode, **{**limits, **overrides}))


def test_only_the_selected_controller_triggers_a_publish():
    manager = forced('WALL')
    assert manager.on_command(Mode.WALL, 0.0, 1.0, 0.0) is True
    assert manager.on_command(Mode.GAP, 0.0, 1.0, 0.0) is False
    assert manager.on_command(Mode.LANE, 0.0, 1.0, 0.0) is False


def test_republish_is_due_before_the_first_output():
    assert forced().republish_due(0.0)


def test_republish_waits_for_the_interval():
    manager = forced(republish_after_s=0.05)
    manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
    manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
    manager.output(0.0)
    assert not manager.republish_due(0.03)
    assert manager.republish_due(0.05)


def test_watchdog_sends_stop_when_commands_stop():
    manager = forced(command_timeout_s=0.25)
    manager.on_scan(CLEAR_SCAN, ANGLES, 0.0)
    manager.on_command(Mode.WALL, 0.0, 1.0, 0.0)
    assert manager.output(0.0).speed == 1.0
    manager.on_scan(CLEAR_SCAN, ANGLES, 0.3)
    assert manager.republish_due(0.3)
    out = manager.output(0.3)
    assert out.mode == Mode.STOP and out.speed == 0.0


def test_republish_interval_is_shorter_than_the_mux_timeout():
    import yaml
    config = NODE.parents[2] / 'bringup' / 'config'
    mux = yaml.safe_load((config / 'mux.yaml').read_text())
    timeout = mux['ackermann_mux']['ros__parameters']['topics']['navigation']['timeout']
    p = make_params()
    assert p.republish_after_s < timeout
    assert 1.0 / p.watchdog_rate_hz <= p.republish_after_s


def test_aeb_reads_only_the_real_lidar():
    # /scan_int(카메라 테이프 포함)로 바꾸면 테이프 앞에서 급정거한다. 토픽은 코드에 고정한다.
    tree = ast.parse(NODE.read_text(encoding='utf-8'))
    consts = {t.id: n.value.value for n in ast.walk(tree) if isinstance(n, ast.Assign)
              for t in n.targets if isinstance(t, ast.Name) and isinstance(n.value, ast.Constant)}
    assert consts['AEB_SCAN_TOPIC'] == '/scan_filtered'
