"""YAML 파라미터와 코드의 파라미터 dataclass가 어긋나지 않는지 검사한다.

오타 하나로 시연 당일 노드가 뜨지 않는 일을 막는다. 차 없이 pytest만으로 잡을 수 있다.
"""
from dataclasses import fields
import pathlib

import pytest
import yaml

from control.core.lane_ctrl import LaneCtrlParams, TurnHoldParams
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
    'lane_follow': (LaneCtrlParams, TurnHoldParams),  # 차선 추종 + 코너 조향 붙잡기 (turn_hold)
    'mode_manager': ManagerParams,
}


def load(name):
    with open(CONFIG / name) as f:
        return yaml.safe_load(f)


# 파생 프로필의 부모. stack.launch.py 가 safe.yaml → 부모 → 프로필 순서로 덮어쓰는 것과 같아야 한다.
PARENT = {'super_fast.yaml': 'fast.yaml'}


def layers(profile):
    """덮어쓰는 순서대로 [safe.yaml, (부모), profile]."""
    chain = [profile]
    while chain[0] in PARENT:
        chain.insert(0, PARENT[chain[0]])
    return ['safe.yaml'] + [name for name in chain if name != 'safe.yaml']


def value_in(profile, node, key):
    """profile 까지 덮어쓴 최종 값 (뒤 파일이 이긴다)."""
    value = load('safe.yaml')[node]['ros__parameters'][key]
    for name in layers(profile)[1:]:
        value = load(name).get(node, {}).get('ros__parameters', {}).get(key, value)
    return value


# 12/10: tea.yaml frequency 는 30 이지만 /scan 은 실제 20.0 Hz 로 나온다 (1208_2235 ~ 1210_1742 bag).
# 모드 전환 시간은 둘 중 느린 쪽으로 센다. 드라이버가 30 Hz 를 다 내게 되면 이 값을 올린다.
MEASURED_SCAN_HZ = 20.0


def scan_hz():
    return min(load('tea.yaml')['ydlidar_ros2_driver_node']['ros__parameters']['frequency'], MEASURED_SCAN_HZ)


def field_names(params_cls):
    if isinstance(params_cls, tuple):
        return set().union(*(field_names(c) for c in params_cls))
    return {f.name for f in fields(params_cls)}


@pytest.mark.parametrize('node, params_cls', NODE_PARAMS.items())
def test_safe_yaml_matches_the_dataclass_exactly(node, params_cls):
    assert set(load('safe.yaml')[node]['ros__parameters']) == field_names(params_cls)


@pytest.mark.parametrize('profile', ['fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_profiles_only_override_known_parameters(profile):
    for node, section in load(profile).items():
        assert node in NODE_PARAMS, f'{profile}: 모르는 노드 {node}'
        unknown = set(section['ros__parameters']) - field_names(NODE_PARAMS[node])
        assert not unknown, f'{profile}: {node} 에 없는 파라미터 {unknown}'


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow', 'lane_follow', 'mode_manager'])
@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_steering_limit_is_not_wider_in_controllers_than_manager(node, profile):
    def value(name, key):
        return value_in(profile, name, key)

    assert value(node, 'max_steer_deg') <= value('mode_manager', 'max_steer_deg')


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow'])
@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_speed_table_shape(node, profile):
    breaks = value_in(profile, node, 'steer_breaks_deg')
    assert len(value_in(profile, node, 'speeds')) == len(breaks) + 1
    assert breaks == sorted(breaks)


@pytest.mark.parametrize('node', ['wall_follow', 'gap_follow'])
@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_steer_mode_is_known(node, profile):
    assert value_in(profile, node, 'steer_mode') in ('pursuit', 'pid')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_lidar_x_is_the_same_in_both_planners(profile):
    # 두 planner 가 같은 LiDAR 위치로 목표점을 후륜축 기준으로 옮겨야 한다.
    nodes = ('wall_planner', 'gap_planner', 'dwa_planner', 'mode_manager')  # mode_manager 는 AEB 경로에 쓴다
    assert len({value_in(profile, node, 'lidar_x') for node in nodes}) == 1


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_no_controller_is_faster_than_the_manager_limit(profile):
    def value(name, key):
        return value_in(profile, name, key)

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


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'super_fast.yaml'])
def test_speed_floor_is_below_every_speed_the_controllers_ask_for(profile):
    def value(name, key):
        return value_in(profile, name, key)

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


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'super_fast.yaml'])
def test_lookahead_is_one_of_the_waypoint_distances(profile):
    dists = load('safe.yaml')['lane_detector']['ros__parameters']['waypoint_dists_m']
    lookahead = value_in(profile, 'lane_follow', 'lookahead_m')
    assert dists[0] <= lookahead <= dists[-1]


def test_recover_is_on_only_where_reverse_was_checked():
    # 12/10 bag 에서 VESC 후진을 확인했다. safe 는 검증된 대비용이라 끈 채로, fast 계열은 켠다 (docs/interfaces.md)
    assert value_in('safe.yaml', 'mode_manager', 'recover_enable') is False
    assert value_in('fast.yaml', 'mode_manager', 'recover_enable') is True
    assert value_in('super_fast.yaml', 'mode_manager', 'recover_enable') is True


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_recover_is_short_and_slow(profile):
    def v(key):
        return value_in(profile, 'mode_manager', key)

    assert 0.0 < v('recover_speed') <= v('max_speed')
    assert v('recover_after_s') > v('aeb_hold_s')  # 저절로 풀릴 기회를 먼저 준다
    assert v('recover_rear_x') > v('recover_dist')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_fsm_leaves_lane_before_lane_follow_stops_commanding(profile):
    # 차선을 잃으면 lane_follow 는 lost_hold_s 뒤 명령을 끊는다. 그 전에 FSM 이 WALL 로 넘어가야
    # 'no command from LANE' 으로 서지 않는다. 스캔은 실차 TEA(tea.yaml frequency)가 가장 느리다 (시뮬 40 Hz).
    slowest_scan_period = 1.0 / scan_hz()
    lost = value_in(profile, 'mode_manager', 'n_lane_lost') * slowest_scan_period
    assert lost < value_in(profile, 'lane_follow', 'lost_hold_s')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_aeb_uses_the_same_wheelbase_as_the_controllers(profile):
    assert value_in(profile, 'mode_manager', 'wheelbase') == value_in(profile, 'wall_follow', 'wheelbase')


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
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


def test_ccw_memory_only_for_the_exit():
    # 12/16 밤: course:=ccw 에서도 DWA(라이다 구간)는 코스 기억을 쓰지 않는다. 기억은 /course_remaining(출구)만,
    # 카메라는 follow_side 를 그대로. 다른 경우(safe 기본, cw)는 예전처럼 DWA 도 기억을 쓴다
    assert value_in('safe.yaml', 'dwa_planner', 'steer_by_memory') is True
    ccw = load('course_ccw.yaml')['dwa_planner']['ros__parameters']
    assert ccw['use_memory'] is True and ccw['steer_by_memory'] is False


@pytest.mark.parametrize('course, side', [('course_cw.yaml', 'left'), ('course_ccw.yaml', 'right')])
def test_course_files_follow_the_outer_lane_line(course, side):
    # stack.launch.py 가 코스 파일을 lane_detector 에도 넘긴다. 카메라 구간 코너는 모두 바퀴 방향으로 꺾으니
    # 바깥 선은 CW 왼쪽, CCW 오른쪽이다 (core/lane.py _pick_side)
    params = load(course)['lane_detector']['ros__parameters']
    assert set(params) <= field_names(LaneParams)
    assert params['follow_side'] == side
    assert set(load(course)) == {'dwa_planner', 'lane_detector', 'lane_follow'}


@pytest.mark.parametrize('course, side', [('course_cw.yaml', 'right'), ('course_ccw.yaml', 'left')])
def test_course_files_hold_turns_toward_the_inner_side(course, side):
    # stack.launch.py 가 코스 파일을 lane_follow 에도 넘긴다. 코너는 바깥 선(follow_side)의 반대쪽으로 꺾는다
    params = load(course)['lane_follow']['ros__parameters']
    assert set(params) <= field_names(TurnHoldParams)
    assert params['turn_side'] == side
    assert load(course)['lane_detector']['ros__parameters']['follow_side'] != side
    assert load('safe.yaml')['lane_follow']['ros__parameters']['turn_side'] == 'none'  # course:=none 이면 꺼짐


def test_follow_side_defaults_to_center():
    from perception.core.lane import FOLLOW_SIDES
    assert load('safe.yaml')['lane_detector']['ros__parameters']['follow_side'] == 'center'
    assert {'center', 'left', 'right'} == set(FOLLOW_SIDES)


def test_dwa_does_not_steer_wider_than_the_controllers():
    # dwa 가 고른 원호를 추종 노드가 ±max_steer_deg 로 자르면 다른 길로 간다
    dwa = load('safe.yaml')['dwa_planner']['ros__parameters']
    for node in ('wall_follow', 'gap_follow'):
        limit = load('safe.yaml')[node]['ros__parameters']['max_steer_deg']
        assert max(dwa['max_steer_left_deg'], dwa['max_steer_right_deg']) <= limit


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'sim.yaml', 'super_fast.yaml'])
def test_dwa_speed_map_matches_wall_follow(profile):
    """dwa_planner 는 계획 속도를 clearance 로 바꿔 보낸다 (speed_to_clearance). wall_follow 와 같은 값이어야 그 속도가 난다."""
    for mine, theirs in (('follow_min_speed', 'min_speed'), ('follow_max_speed', 'max_speed'),
                         ('follow_slow_dist', 'slow_dist'), ('follow_fast_dist', 'fast_dist')):
        assert value_in(profile, 'dwa_planner', mine) == value_in(profile, 'wall_follow', theirs), mine


@pytest.mark.parametrize('profile', ['fast.yaml', 'super_fast.yaml'])
def test_gap_follow_reads_dwa_speed_like_wall_follow(profile):
    """고속(max_lat_accel > 0)이면 DWA 가 계획 속도를 wall_follow 규칙의 clearance 로 보낸다. GAP 에서 따라가는
    gap_follow 도 같은 규칙·같은 조향 표여야 그 속도가 난다 (12/11, 예전 값은 박스 옆을 0.8~1.1 m/s 로 묶었다)."""
    assert value_in(profile, 'dwa_planner', 'max_lat_accel') > 0.0
    for key in ('min_speed', 'max_speed', 'slow_dist', 'fast_dist', 'steer_breaks_deg', 'speeds'):
        assert value_in(profile, 'gap_follow', key) == value_in(profile, 'wall_follow', key), key


@pytest.mark.parametrize('profile', ['safe.yaml', 'fast.yaml', 'super_fast.yaml', 'sim.yaml'])
def test_plan_rise_is_the_car_acceleration(profile):
    """dwa_planner plan_rise (계획 속도를 올리는 기울기)는 mode_manager max_accel 과 같게 둔다 (0 이면 끔).
    더 크면 깜빡임이 다시 램프를 올리고, 작으면 차가 낼 수 있는 가속을 막는다."""
    rise = value_in(profile, 'dwa_planner', 'plan_rise')
    assert rise == 0.0 or rise == value_in(profile, 'mode_manager', 'max_accel')


@pytest.mark.parametrize('profile', ['fast.yaml', 'super_fast.yaml'])
@pytest.mark.parametrize('key', ['n_obstacle', 'n_clear', 'n_lane', 'n_walls', 'n_lane_zone'])
def test_fast_mode_switch_within_015_s(key, profile):
    # fast 는 3 m/s 까지 달린다. 0.15초면 0.45 m. 폭 1.2 m 차선에서 그보다 늦게 모드를 바꾸면 늦다 (12/8).
    scan_period = 1.0 / scan_hz()
    assert value_in(profile, 'mode_manager', key) * scan_period <= 0.15 + 1e-9  # 3 × 0.05 의 부동소수 오차


@pytest.mark.parametrize('profile', ['fast.yaml', 'super_fast.yaml'])
def test_fast_lane_lost_waits_through_short_flicker(profile):
    # 12/15: n_lane_lost 는 0.15초 규칙에서 뺀다. 덕트 출구 직후 차선이 0.15초 깜빡여도 WALL 로 돌아가 카메라 구간을 망쳤다
    # (1215_2211, 2303). 차선 구간에서 0.3초(LANE 2.0 m/s 로 0.6 m)까지는 lane_follow 가 마지막 경로로 간다.
    scan_period = 1.0 / scan_hz()
    assert 0.15 < value_in(profile, 'mode_manager', 'n_lane_lost') * scan_period <= 0.3 + 1e-9


def test_super_fast_is_layered_on_fast():
    # stack.launch.py: profile:=super_fast 면 safe → fast → super_fast. 안 덮은 값은 fast 값이어야 한다.
    assert layers('super_fast.yaml') == ['safe.yaml', 'fast.yaml', 'super_fast.yaml']
    assert value_in('super_fast.yaml', 'dwa_planner', 'w_smooth') == value_in('fast.yaml', 'dwa_planner', 'w_smooth')
    assert value_in('super_fast.yaml', 'mode_manager', 'lane_max_speed') == value_in('fast.yaml', 'mode_manager', 'lane_max_speed')


@pytest.mark.parametrize('profile', ['fast.yaml', 'super_fast.yaml'])
def test_dwa_can_see_far_enough_to_stop_from_top_speed(profile):
    # core/dwa.py stop_speed: 보이는 길(최대 max_range) 안에 설 수 있는 속도만 낸다.
    # max_range 가 짧으면 follow_max_speed 를 올려도 그 속도가 안 난다.
    def v(key):
        return value_in(profile, 'dwa_planner', key)
    a, t = v('brake_decel'), v('latency')
    top = v('follow_max_speed')
    assert v('max_range') - v('stop_margin') >= top * t + top ** 2 / (2 * a)


def test_course_reset_needs_a_real_lane_run():
    # 1215_2211·2303: 출구 직후 LANE 0.2~1.1 m 만에 WALL 로 돌아온 것까지 덕트 입구로 맞췄다. 진짜 입구는 LANE 7.2~9.8 m 뒤
    reset = value_in('safe.yaml', 'dwa_planner', 'reset_min_lane_m')
    assert 1.1 < reset < 7.2
