"""맵 기반 주행 전체: 드라이버 + 측위 + 우리 노드 + 글로벌 경로 + 경로 추종. 2차 시도(속도형)용.

    ros2 launch bringup map_race.launch.py map:=track1 profile:=fast camera_serial:=25320907
시뮬레이터 (f1sim_ms 가 지도·TF·odom 을 낸다. 드라이버와 Cartographer 는 띄우지 않는다):
    ros2 launch bringup map_race.launch.py sim:=true profile:=sim_race raceline:=<csv 경로>

mode_manager 가 GB_TRACK(맵 경로)과 REACTIVE(WALL/GAP/LANE)를 고른다. 조건은 docs/map_race.md.
레포 루트에서 실행한다 (maps/ 를 레포 루트 기준으로 찾는다).
"""
import os

from ament_index_python.packages import get_package_share_directory
from bringup.domain import ROS_DOMAIN_ID
from bringup.launch_utils import static_tf
from bringup.mount import load_mount, sensor_pose
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include(file_name, condition=None, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('bringup'), 'launch', file_name])),
        launch_arguments={k: v for k, v in args.items()}.items(), condition=condition)


def generate_launch_description():
    mount = load_mount(os.path.join(get_package_share_directory('bringup'), 'config'))
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    arg = LaunchConfiguration
    sim = arg('sim')
    params = [PathJoinSubstitution([config, 'safe.yaml']),
              PathJoinSubstitution([config, [arg('profile'), '.yaml']])]
    default_csv = PathJoinSubstitution([os.getcwd(), 'maps', arg('map'), 'raceline.csv'])
    csv = PythonExpression(["'", arg('raceline'), "' or '", default_csv, "'"])
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('map', default_value='', description='maps/ 아래 지도 이름'),
        DeclareLaunchArgument('raceline', default_value='', description='비우면 maps/<map>/raceline.csv'),
        DeclareLaunchArgument('profile', default_value='safe', description='safe | fast | sim_race'),
        DeclareLaunchArgument('force_mode', default_value='AUTO', description='GB_TRACK 이면 경로만'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('imu', default_value='false'),
        DeclareLaunchArgument('motor', default_value='3300'),
        DeclareLaunchArgument('camera_serial', default_value=''),
        include('drivers.launch.py', UnlessCondition(sim), motor=arg('motor'), use_camera='true',
                camera_serial=arg('camera_serial')),
        include('localization.launch.py', UnlessCondition(sim), map=arg('map'), imu=arg('imu')),
        # 시뮬레이터에는 base_link → laser TF 가 없다 (drivers.launch.py 가 내는 것)
        static_tf('static_tf_laser', mount['laser_frame'], sensor_pose(mount, 'laser'),
                  condition=IfCondition(sim)),
        include('stack.launch.py', profile=arg('profile'), force_mode=arg('force_mode'),
                use_global_path='true'),
        Node(package='planner', executable='global_path_node', name='global_path', output='screen',
             parameters=params + [{'raceline_csv': ParameterValue(csv, value_type=str)}]),
        Node(package='planner', executable='loc_quality_node', name='loc_quality', output='screen',
             parameters=params, condition=IfCondition(sim)),
        Node(package='control', executable='track_follow_node', name='track_follow', output='screen',
             parameters=params),
    ])
