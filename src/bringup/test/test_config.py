"""YAML 파라미터와 코드의 파라미터 dataclass가 어긋나지 않는지 검사한다.

오타 하나로 시연 당일 노드가 뜨지 않는 일을 막는다. 차 없이 pytest만으로 잡을 수 있다.
"""
from dataclasses import fields
import pathlib

import pytest
import yaml

from control.core.gap import GapParams
from control.core.lane_ctrl import LaneCtrlParams
from control.core.wall import WallParams
from mode_manager.core.manager import ManagerParams
from perception.core.lane import LaneParams
from perception.core.scan_utils import ScanFilterParams

CONFIG = pathlib.Path(__file__).parents[1] / 'config'
NODE_PARAMS = {
    'scan_filter': ScanFilterParams,
    'lane_detector': LaneParams,
    'wall_follow': WallParams,
    'gap_follow': GapParams,
    'lane_follow': LaneCtrlParams,
    'mode_manager': ManagerParams,
}


def load(name):
    with open(CONFIG / name) as f:
        return yaml.safe_load(f)


def field_names(params_cls):
    return {f.name for f in fields(params_cls)}


@pytest.mark.parametrize('node, params_cls', NODE_PARAMS.items())
def test_safe_yaml_matches_the_dataclass_exactly(node, params_cls):
    assert set(load('safe.yaml')[node]['ros__parameters']) == field_names(params_cls)


@pytest.mark.parametrize('profile', ['fast.yaml', 'sim.yaml'])
def test_profiles_only_override_known_parameters(profile):
    for node, section in load(profile).items():
        assert node in NODE_PARAMS, f'{profile}: 모르는 노드 {node}'
        unknown = set(section['ros__parameters']) - field_names(NODE_PARAMS[node])
        assert not unknown, f'{profile}: {node} 에 없는 파라미터 {unknown}'


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow', 'lane_follow', 'mode_manager'])
@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_steering_limit_is_not_wider_in_controllers_than_manager(node, profile):
    safe = load('safe.yaml')
    overrides = load(profile)

    def value(name, key):
        section = overrides.get(name, {}).get('ros__parameters', {})
        return section.get(key, safe[name]['ros__parameters'][key])

    assert value(node, 'max_steer_deg') <= value('mode_manager', 'max_steer_deg')


def test_wall_speed_table_shape():
    params = load('safe.yaml')['wall_follow']['ros__parameters']
    assert len(params['speeds']) == len(params['steer_breaks_deg']) + 1
    assert params['steer_breaks_deg'] == sorted(params['steer_breaks_deg'])


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml'])
def test_no_controller_is_faster_than_the_manager_limit(profile):
    safe = load('safe.yaml')
    overrides = load(profile)

    def value(name, key):
        section = overrides.get(name, {}).get('ros__parameters', {})
        return section.get(key, safe[name]['ros__parameters'][key])

    limit = value('mode_manager', 'max_speed')
    assert max(value('wall_follow', 'speeds')) <= limit
    assert value('gap_follow', 'max_speed') <= limit
    assert value('lane_follow', 'speed') <= limit


def test_camera_off_values_stay_strings():
    # YAML에서 따옴표 없는 Off 는 false가 되어 카메라 드라이버가 거부한다.
    params = load('camera.yaml')['flir_camera']['ros__parameters']
    for key in ('exposure_auto', 'gain_auto', 'trigger_mode'):
        assert params[key] == 'Off'


@pytest.mark.parametrize('motor', ['motor_a.yaml', 'motor_b.yaml'])
def test_motor_files_define_all_gains(motor):
    params = load(motor)['/**']['ros__parameters']
    assert set(params) == {
        'speed_to_erpm_gain', 'speed_to_erpm_offset',
        'steering_angle_to_servo_gain', 'steering_angle_to_servo_offset'}
