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
from local_grid.core.grid import LocalGridParams
from mode_manager.core.manager import ManagerParams
from perception.core.lane import LaneParams
from perception.core.model_io import WaypointModelParams
from perception.core.scan_utils import ScanFilterParams
from perception.core.tape import TapeParams

CONFIG = pathlib.Path(__file__).parents[1] / 'config'
# 노드 하나가 파라미터 묶음을 여러 개 읽을 수 있다 (lane_detector = 차선 + 테이프).
NODE_PARAMS = {
    'scan_filter': ScanFilterParams,
    'lane_detector': (LaneParams, TapeParams),
    'local_grid': LocalGridParams,
    'lane_model': WaypointModelParams,
    'wall_follow': WallParams,
    'gap_follow': GapParams,
    'lane_follow': LaneCtrlParams,
    'mode_manager': ManagerParams,
}


def load(name):
    with open(CONFIG / name) as f:
        return yaml.safe_load(f)


def field_names(params_cls):
    classes = params_cls if isinstance(params_cls, tuple) else (params_cls,)
    return {f.name for cls in classes for f in fields(cls)}


@pytest.mark.parametrize('node, params_cls', NODE_PARAMS.items())
def test_safe_yaml_matches_the_dataclass_exactly(node, params_cls):
    assert set(load('safe.yaml')[node]['ros__parameters']) == field_names(params_cls)


@pytest.mark.parametrize('profile', ['fast.yaml', 'sim.yaml', 'autolab.yaml'])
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
    for key in ('gain_auto', 'trigger_mode'):
        assert params[key] == 'Off'
    assert params['exposure_auto'] in ('Off', 'Continuous')


def test_right_steering_limit_is_not_wider_than_left():
    params = load('safe.yaml')['mode_manager']['ros__parameters']
    assert 0.0 < params['max_steer_right_deg'] <= params['max_steer_deg']


def test_aeb_geometry_matches_the_controllers():
    safe = load('safe.yaml')
    manager = safe['mode_manager']['ros__parameters']
    assert manager['wheelbase'] == safe['lane_follow']['ros__parameters']['wheelbase']
    assert manager['lidar_x'] == safe['gap_follow']['ros__parameters']['lidar_x']


def test_alongside_box_is_narrower_than_the_track():
    # 넓으면 결측으로 쪼개진 벽 조각이 "옆의 장애물"로 잡혀 GAP 에서 못 나온다.
    safe = load('safe.yaml')
    assert (safe['mode_manager']['ros__parameters']['alongside_half_width']
            < safe['wall_follow']['ros__parameters']['half_width'])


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


@pytest.mark.parametrize('motor', ['motor_3300.yaml', 'motor_4100.yaml'])
def test_odom_gain_undoes_the_driver_sign_flip(motor):
    # 설치된 vesc_to_odom.cpp 는 v = (-ERPM - offset) / gain 으로 부호를 뒤집는다.
    # 그래서 vesc_to_odom_node 만 게인과 오프셋을 명령 쪽의 반대 부호로 둔다.
    # 게인을 다시 잴 때 한쪽만 고치면 odom 이 조용히 틀어지므로 여기서 막는다.
    shared = load(motor)['/**']['ros__parameters']
    odom = load(motor)['/vesc_to_odom_node']['ros__parameters']
    assert odom['speed_to_erpm_gain'] == -shared['speed_to_erpm_gain']
    assert odom['speed_to_erpm_offset'] == -shared['speed_to_erpm_offset']

    for speed in (0.5, -0.5, 2.0):  # 명령 → ERPM → odom 을 드라이버 식 그대로 따라간다
        erpm = shared['speed_to_erpm_gain'] * speed + shared['speed_to_erpm_offset']
        odom_speed = (-erpm - odom['speed_to_erpm_offset']) / odom['speed_to_erpm_gain']
        assert odom_speed == pytest.approx(speed)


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


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_monitor_cap_sits_between_the_speed_floor_and_the_limit(profile):
    # 상한이 min_speed 보다 낮으면 limit_speed 가 다시 올려 버리고, max_speed 보다 높으면 아무 일도 안 한다.
    safe = load('safe.yaml')['mode_manager']['ros__parameters']
    p = {**safe, **load(profile).get('mode_manager', {}).get('ros__parameters', {})}
    assert p['min_speed'] < p['monitor_speed_cap'] < p['max_speed']


def test_monitor_release_is_below_the_engage_threshold():
    p = load('safe.yaml')['mode_manager']['ros__parameters']
    assert 0.0 < p['monitor_release_m'] < p['monitor_dev_m']
    assert p['monitor_min_width_m'] < p['monitor_max_width_m']
    assert 1 <= p['monitor_min_valid'] <= len(p['monitor_xs_m'])


def test_monitor_compares_at_the_model_waypoint_distances():
    # 모델 meta.json 의 waypoint_dists_m 은 lane_detector 의 waypoint_dists_m 과 같게 학습했다.
    safe = load('safe.yaml')
    xs = safe['mode_manager']['ros__parameters']['monitor_xs_m']
    assert xs == safe['lane_detector']['ros__parameters']['waypoint_dists_m']
    assert all(isinstance(x, float) for x in xs)   # ROS double 배열. 정수가 섞이면 노드가 뜨지 않는다
