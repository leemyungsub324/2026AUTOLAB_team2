"""우리 노드를 띄운다. 드라이버는 띄우지 않는다.

    ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP

profile: fast(기본) | safe | sim | super_fast. 파라미터는 safe.yaml 위에 <profile>.yaml 을 덮어쓴다.
    super_fast 는 fast 에서 파생: safe.yaml → fast.yaml → super_fast.yaml 순서로 덮어쓴다.
force_mode: AUTO | LANE | WALL | GAP. 고정하면 제어기 하나만 시험할 수 있고 AEB는 그대로 동작한다.
use_model: true 면 waypoint 모델 노드(lane_model)도 띄운다. model_dir 에 model.onnx 와 meta.json 이 있어야 한다.
    false(기본값)면 차선 구간을 고전 검출만으로 달린다.
planner: dwa(기본) | wall_gap. dwa 면 wall_planner, gap_planner 대신 dwa_planner 하나가 /path_dwa 를 내고
    wall_follow, gap_follow 가 그것을 따라간다. 모드 전환(LANE/WALL/GAP)과 AEB 는 그대로다.
course: none(기본) | ccw | cw. planner:=dwa 일 때 코스 기억을 켠다 (config/course_<course>.yaml).
    lane_detector 는 planner 와 상관없이 그 파일의 follow_side(바깥 선만 따라가기)를 읽는다.

    ros2 launch bringup stack.launch.py course:=cw          # fast + dwa + 코스 기억

노드는 터미널 설정과 상관없이 ROS_DOMAIN_ID=2 로 뜬다. 시뮬레이터와 ros2 topic 을 쓰는 터미널은
export ROS_DOMAIN_ID=2 를 먼저 해야 서로 보인다.
"""
from bringup.domain import ROS_DOMAIN_ID
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    profile = LaunchConfiguration('profile')
    # 파생 프로필의 부모. 부모가 없으면 safe 를 한 번 더 읽는다 (값은 같다).
    parent = PythonExpression(["'fast' if '", profile, "' == 'super_fast' else 'safe'"])
    params = [
        PathJoinSubstitution([config, 'safe.yaml']),
        PathJoinSubstitution([config, [parent, '.yaml']]),
        PathJoinSubstitution([config, [profile, '.yaml']]),
    ]

    def node(package, name, extra_params=(), remappings=(), condition=None):
        return Node(
            package=package,
            executable=name + '_node',
            name=name,
            output='screen',
            parameters=params + list(extra_params),
            remappings=list(remappings),
            condition=condition,
        )

    use_dwa = PythonExpression(["'", LaunchConfiguration('planner'), "' == 'dwa'"])

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('profile', default_value='fast'),
        DeclareLaunchArgument('force_mode', default_value='AUTO'),
        # lane_detector(바깥 선)와 dwa_planner(코스 기억)가 읽으니 두 노드보다 먼저 선언한다
        DeclareLaunchArgument('course', default_value='none',
                              description='none | ccw | cw. lane_detector 바깥 선, planner:=dwa 면 코스 기억'),
        # 카메라 드라이버의 실제 토픽은 <노드 이름>/image_raw 다. drivers.launch.py 참고.
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        node('perception', 'scan_filter'),
        DeclareLaunchArgument('use_model', default_value='false'),
        DeclareLaunchArgument('model_dir', default_value='models/current',
                              description='model.onnx, meta.json 폴더. 레포 루트 기준 또는 절대 경로'),
        # course:=cw|ccw 면 코스 파일의 lane_detector.follow_side (바깥 선) 도 읽는다. none 이면 safe 의 center
        node('perception', 'lane_detector',
             extra_params=[{'calib_file': PathJoinSubstitution([config, 'ost.yaml'])}],
             remappings=[('/image_raw', LaunchConfiguration('image_topic'))],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('course'), "' == 'none'"]))),
        node('perception', 'lane_detector',
             extra_params=[{'calib_file': PathJoinSubstitution([config, 'ost.yaml'])},
                           PathJoinSubstitution([config, ['course_', LaunchConfiguration('course'), '.yaml']])],
             remappings=[('/image_raw', LaunchConfiguration('image_topic'))],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('course'), "' != 'none'"]))),
        node('perception', 'lane_model',
             extra_params=[{'model_dir': ParameterValue(
                 LaunchConfiguration('model_dir'), value_type=str)}],
             condition=IfCondition(LaunchConfiguration('use_model'))),
        DeclareLaunchArgument('planner', default_value='dwa', description='dwa | wall_gap'),
        # 기본: wall_planner + gap_planner
        node('local_planner', 'wall_planner', condition=UnlessCondition(use_dwa)),  # /scan_filtered → /path_wall
        node('local_planner', 'gap_planner', condition=UnlessCondition(use_dwa)),   # /scan_filtered → /path_gap
        node('control', 'wall_follow', condition=UnlessCondition(use_dwa)),         # /path_wall → /drive_wall
        node('control', 'gap_follow', condition=UnlessCondition(use_dwa)),          # /path_gap  → /drive_gap
        # planner:=dwa: dwa_planner 하나가 /path_dwa 를 내고 두 추종 노드가 그것을 따라간다
        node('local_planner', 'dwa_planner', condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('planner'), "' == 'dwa' and '", LaunchConfiguration('course'), "' == 'none'"]))),
        node('local_planner', 'dwa_planner',
             extra_params=[PathJoinSubstitution([config, ['course_', LaunchConfiguration('course'), '.yaml']])],
             condition=IfCondition(PythonExpression(
                 ["'", LaunchConfiguration('planner'), "' == 'dwa' and '", LaunchConfiguration('course'), "' != 'none'"]))),
        # 목표점이 없으면(valid=false) 멈춘다. wall_follow 의 lost_speed(0.4)는 "벽이 안 보이면 천천히 직진"이라
        # DWA 가 막혔다고 할 때 그대로 가면 안 된다.
        node('control', 'wall_follow', extra_params=[{'lost_speed': 0.0}],
             remappings=[('/path_wall', '/path_dwa')], condition=IfCondition(use_dwa)),
        node('control', 'gap_follow', remappings=[('/path_gap', '/path_dwa')], condition=IfCondition(use_dwa)),
        # course:=cw|ccw 면 코스 파일의 lane_follow.turn_side (코너 조향 붙잡기) 도 읽는다. none 이면 safe 의 none (꺼짐)
        node('control', 'lane_follow',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('course'), "' == 'none'"]))),
        node('control', 'lane_follow',
             extra_params=[PathJoinSubstitution([config, ['course_', LaunchConfiguration('course'), '.yaml']])],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('course'), "' != 'none'"]))),
        node('mode_manager', 'mode_manager',
             extra_params=[{'force_mode': LaunchConfiguration('force_mode')}]),
    ])
