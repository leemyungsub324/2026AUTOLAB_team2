"""YAML 파라미터와 코드의 파라미터 dataclass가 어긋나지 않는지 검사한다.

오타 하나로 시연 당일 노드가 뜨지 않는 일을 막는다. 차 없이 pytest만으로 잡을 수 있다.
"""
from dataclasses import fields
import pathlib

import pytest
import yaml

from control.core.gap import GapParams
from control.core.lane_ctrl import LaneCtrlParams
from control.core.track import TrackParams
from control.core.wall import WallParams
from mode_manager.core.manager import ManagerParams
from perception.core.lane import LaneParams
from perception.core.model_io import WaypointModelParams
from perception.core.scan_utils import ScanFilterParams
from planner.core.quality import GlobalPathParams, LocQualityParams

CONFIG = pathlib.Path(__file__).parents[1] / 'config'
NODE_PARAMS = {
    'scan_filter': ScanFilterParams,
    'lane_detector': LaneParams,
    'lane_model': WaypointModelParams,
    'wall_follow': WallParams,
    'gap_follow': GapParams,
    'lane_follow': LaneCtrlParams,
    'mode_manager': ManagerParams,
    'track_follow': TrackParams,
    'global_path': GlobalPathParams,
    'loc_quality': LocQualityParams,
}


def load(name):
    with open(CONFIG / name) as f:
        return yaml.safe_load(f)


def field_names(params_cls):
    return {f.name for f in fields(params_cls)}


@pytest.mark.parametrize('node, params_cls', NODE_PARAMS.items())
def test_safe_yaml_matches_the_dataclass_exactly(node, params_cls):
    assert set(load('safe.yaml')[node]['ros__parameters']) == field_names(params_cls)


@pytest.mark.parametrize('profile', ['fast.yaml', 'sim.yaml', 'sim_race.yaml'])
def test_profiles_only_override_known_parameters(profile):
    for node, section in load(profile).items():
        assert node in NODE_PARAMS, f'{profile}: 모르는 노드 {node}'
        unknown = set(section['ros__parameters']) - field_names(NODE_PARAMS[node])
        assert not unknown, f'{profile}: {node} 에 없는 파라미터 {unknown}'


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow', 'lane_follow', 'track_follow',
                                  'mode_manager'])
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


@pytest.mark.parametrize('motor', ['motor_3300.yaml', 'motor_4100.yaml'])
def test_motor_files_define_all_gains(motor):
    params = load(motor)['/**']['ros__parameters']
    assert set(params) == {
        'speed_to_erpm_gain', 'speed_to_erpm_offset',
        'steering_angle_to_servo_gain', 'steering_angle_to_servo_offset'}


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml'])
def test_speed_floor_is_below_every_speed_the_controllers_ask_for(profile):
    safe = load('safe.yaml')
    overrides = load(profile)

    def value(name, key):
        section = overrides.get(name, {}).get('ros__parameters', {})
        return section.get(key, safe[name]['ros__parameters'][key])

    floor = value('mode_manager', 'min_speed')
    assert floor <= min(value('wall_follow', 'speeds'))
    assert floor <= value('gap_follow', 'min_speed')
    assert floor <= value('lane_follow', 'lost_speed')


def test_wheelbase_is_the_same_everywhere():
    vesc = load('vesc.yaml')['vesc_to_odom_node']['ros__parameters']['wheelbase']
    assert load('safe.yaml')['lane_follow']['ros__parameters']['wheelbase'] == vesc


def test_waypoints_fit_inside_the_bev():
    params = load('safe.yaml')['lane_detector']['ros__parameters']
    dists = params['waypoint_dists_m']
    assert dists == sorted(dists)
    assert params['bev_x_range_m'][0] < dists[0] and dists[-1] < params['bev_x_range_m'][1]


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml'])
def test_lookahead_is_one_of_the_waypoint_distances(profile):
    dists = load('safe.yaml')['lane_detector']['ros__parameters']['waypoint_dists_m']
    section = load(profile).get('lane_follow', {}).get('ros__parameters', {})
    lookahead = section.get(
        'lookahead_m', load('safe.yaml')['lane_follow']['ros__parameters']['lookahead_m'])
    assert dists[0] <= lookahead <= dists[-1]


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml'])
def test_track_follow_limits(profile):
    safe = load('safe.yaml')
    over = load(profile)

    def value(name, key):
        return over.get(name, {}).get('ros__parameters', {}).get(
            key, safe[name]['ros__parameters'][key])

    assert value('track_follow', 'min_speed') >= value('mode_manager', 'min_speed')
    assert len(value('track_follow', 'sector_starts_m')) == len(value('track_follow', 'sector_scales'))
    assert value('track_follow', 'wheelbase') == value('lane_follow', 'wheelbase')
    assert value('track_follow', 'lookahead_max_m') == value('lane_follow', 'lookahead_m')
