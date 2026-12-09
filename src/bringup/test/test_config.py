"""YAML 파라미터와 코드의 파라미터 dataclass가 어긋나지 않는지 검사한다.

오타 하나로 시연 당일 노드가 뜨지 않는 일을 막는다. 차 없이 pytest만으로 잡을 수 있다.
"""
from dataclasses import fields
import pathlib

import pytest
import yaml

from control.core.lane_ctrl import LaneCtrlParams
from control.core.tracking import TrackParams
from local_planner.core.course import CourseInputParams, CourseParams
from local_planner.core.dwa import DwaParams
from local_planner.core.gap import GapParams
from local_planner.core.wall import WallParams
from mode_manager.core.manager import ManagerParams
from perception.core.lane import LaneParams
from perception.core.model_io import WaypointModelParams
from perception.core.scan_utils import ScanFilterParams

CONFIG = pathlib.Path(__file__).parents[1] / 'config'
NODE_PARAMS = {
    'scan_filter': ScanFilterParams,
    'lane_detector': LaneParams,
    'lane_model': WaypointModelParams,
    'wall_planner': WallParams,
    'gap_planner': GapParams,
    'dwa_planner': (DwaParams, CourseParams, CourseInputParams),  # 한 노드가 세 dataclass 를 읽는다
    'wall_follow': TrackParams,
    'gap_follow': TrackParams,
    'lane_follow': LaneCtrlParams,
    'mode_manager': ManagerParams,
}


def load(name):
    with open(CONFIG / name) as f:
        return yaml.safe_load(f)


def field_names(params_cls):
    if isinstance(params_cls, tuple):
        return set().union(*(field_names(c) for c in params_cls))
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


def value_in(profile, node, key):
    """profile 이 덮어쓴 값, 없으면 safe.yaml 값."""
    section = load(profile).get(node, {}).get('ros__parameters', {})
    return section.get(key, load('safe.yaml')[node]['ros__parameters'][key])


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow'])
@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_speed_table_shape(node, profile):
    breaks = value_in(profile, node, 'steer_breaks_deg')
    assert len(value_in(profile, node, 'speeds')) == len(breaks) + 1
    assert breaks == sorted(breaks)


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow'])
@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_steer_mode_is_known(node, profile):
    assert value_in(profile, node, 'steer_mode') in ('pursuit', 'pid')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_lidar_x_is_the_same_in_both_planners(profile):
    # 두 planner 가 같은 LiDAR 위치로 목표점을 후륜축 기준으로 옮겨야 한다.
    nodes = ('wall_planner', 'gap_planner', 'dwa_planner', 'mode_manager')  # mode_manager 는 AEB 경로에 쓴다
    assert len({value_in(profile, node, 'lidar_x') for node in nodes}) == 1


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_no_controller_is_faster_than_the_manager_limit(profile):
    safe = load('safe.yaml')
    overrides = load(profile)

    def value(name, key):
        section = overrides.get(name, {}).get('ros__parameters', {})
        return section.get(key, safe[name]['ros__parameters'][key])

    limit = value('mode_manager', 'max_speed')
    for node in ('wall_follow', 'gap_follow'):
        # 실제 속도는 min(clearance 규칙, 조향각 표) 라서 둘 중 큰 쪽 상한만 넘지 않으면 된다
        assert min(value(node, 'max_speed'), max(value(node, 'speeds'))) <= limit
    assert value('lane_follow', 'speed') <= limit
    lane_limit = value('mode_manager', 'lane_max_speed')
    assert value('mode_manager', 'min_speed') <= lane_limit <= limit
    # lane_follow 가 상한보다 빠르게 내면 설정값이 말없이 무시된다
    assert value('lane_follow', 'speed') <= lane_limit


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
    for node in ('wall_follow', 'gap_follow'):
        assert floor <= min(value(node, 'min_speed'), min(value(node, 'speeds')))
    assert floor <= value('wall_follow', 'lost_speed')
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
    for node in ('lane_follow', 'wall_follow', 'gap_follow'):
        assert load('safe.yaml')[node]['ros__parameters']['wheelbase'] == vesc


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


def test_recover_is_off_on_the_real_car_until_reverse_is_checked():
    # VESC 후진(음수 속도)을 실차에서 확인하기 전까지 safe, fast 는 후진하지 않는다 (docs/interfaces.md)
    assert value_in('safe.yaml', 'mode_manager', 'recover_enable') is False
    assert value_in('fast.yaml', 'mode_manager', 'recover_enable') is False


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_recover_is_short_and_slow(profile):
    def v(key):
        return value_in(profile, 'mode_manager', key)

    assert 0.0 < v('recover_speed') <= v('max_speed')
    assert v('recover_after_s') > v('aeb_hold_s')  # 저절로 풀릴 기회를 먼저 준다
    assert v('recover_rear_x') > v('recover_dist')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_fsm_leaves_lane_before_lane_follow_stops_commanding(profile):
    # 차선을 잃으면 lane_follow 는 lost_hold_s 뒤 명령을 끊는다. 그 전에 FSM 이 WALL 로 넘어가야
    # 'no command from LANE' 으로 서지 않는다. 스캔은 실차 TEA(tea.yaml frequency)가 가장 느리다 (시뮬 40 Hz).
    slowest_scan_period = 1.0 / load('tea.yaml')['ydlidar_ros2_driver_node']['ros__parameters']['frequency']
    lost = value_in(profile, 'mode_manager', 'n_lane_lost') * slowest_scan_period
    assert lost < value_in(profile, 'lane_follow', 'lost_hold_s')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_aeb_uses_the_same_wheelbase_as_the_controllers(profile):
    assert value_in(profile, 'mode_manager', 'wheelbase') == value_in(profile, 'wall_follow', 'wheelbase')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_gap_passes_wider_than_the_aeb_path(profile):
    # gap 이 박스 옆을 지나는 여유가 AEB 경로 반폭과 같으면 지날 때마다 AEB 가 걸린다 (2026-12-02 시뮬)
    assert value_in(profile, 'gap_planner', 'half_width') > value_in(profile, 'mode_manager', 'ttc_half_width')


@pytest.mark.parametrize('course', ['course_ccw.yaml', 'course_cw.yaml'])
def test_course_files_only_set_course_inputs(course):
    # planner:=dwa course:=... 로 safe.yaml 위에 덮어쓴다. legs 는 [길이, 각, 폭] 의 묶음이다.
    params = load(course)['dwa_planner']['ros__parameters']
    assert set(params) <= field_names(CourseInputParams)
    legs = params['legs']
    assert len(legs) % 3 == 0 and len(legs) >= 3
    assert all(length > 0 and width > 0 for length, _, width in zip(legs[0::3], legs[1::3], legs[2::3]))
    assert legs[-2] == 0  # 마지막 구간 끝은 덕트 끝이라 꺾지 않는다


def test_dwa_does_not_steer_wider_than_the_controllers():
    # dwa 가 고른 원호를 추종 노드가 ±max_steer_deg 로 자르면 다른 길로 간다
    dwa = load('safe.yaml')['dwa_planner']['ros__parameters']
    for node in ('wall_follow', 'gap_follow'):
        limit = load('safe.yaml')[node]['ros__parameters']['max_steer_deg']
        assert max(dwa['max_steer_left_deg'], dwa['max_steer_right_deg']) <= limit


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml'])
def test_dwa_speed_map_matches_wall_follow(profile):
    """dwa_planner 는 계획 속도를 clearance 로 바꿔 보낸다 (speed_to_clearance). wall_follow 와 같은 값이어야 그 속도가 난다."""
    for mine, theirs in (('follow_min_speed', 'min_speed'), ('follow_max_speed', 'max_speed'),
                         ('follow_slow_dist', 'slow_dist'), ('follow_fast_dist', 'fast_dist')):
        assert value_in(profile, 'dwa_planner', mine) == value_in(profile, 'wall_follow', theirs), mine


@pytest.mark.parametrize('key', ['n_obstacle', 'n_clear', 'n_lane', 'n_walls', 'n_lane_lost', 'n_lane_zone'])
def test_fast_mode_switch_within_015_s(key):
    # fast 는 3 m/s 까지 달린다. 0.15초면 0.45 m. 폭 1.2 m 차선에서 그보다 늦게 모드를 바꾸면 늦다 (12/8).
    scan_period = 1.0 / load('tea.yaml')['ydlidar_ros2_driver_node']['ros__parameters']['frequency']
    assert value_in('fast.yaml', 'mode_manager', key) * scan_period <= 0.15
