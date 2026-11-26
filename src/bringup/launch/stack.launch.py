"""우리 노드를 띄운다. 드라이버는 띄우지 않는다.

    ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP

profile: safe | fast | sim. 파라미터는 safe.yaml 위에 <profile>.yaml 을 덮어쓴다.
force_mode: AUTO | LANE | WALL | GAP. 고정하면 제어기 하나만 시험할 수 있고 AEB는 그대로 동작한다.
use_model: true 면 waypoint 모델 노드(lane_model)도 띄운다. model_dir 에 model.onnx 와 meta.json 이 있어야 한다.
    false(기본값)면 차선 구간을 고전 검출만으로 달린다.

노드는 터미널 설정과 상관없이 ROS_DOMAIN_ID=2 로 뜬다. 시뮬레이터와 ros2 topic 을 쓰는 터미널은
export ROS_DOMAIN_ID=2 를 먼저 해야 서로 보인다.
"""
from bringup.domain import ROS_DOMAIN_ID
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    params = [
        PathJoinSubstitution([config, 'safe.yaml']),
        PathJoinSubstitution([config, [LaunchConfiguration('profile'), '.yaml']]),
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

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('profile', default_value='safe'),
        DeclareLaunchArgument('force_mode', default_value='AUTO'),
        DeclareLaunchArgument('use_global_path', default_value='false',
                              description='true 면 mode_manager 가 GB_TRACK(맵 경로)을 쓴다. map_race.launch.py 가 켠다'),
        # 카메라 드라이버의 실제 토픽은 <노드 이름>/image_raw 다. drivers.launch.py 참고.
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        node('perception', 'scan_filter'),
        DeclareLaunchArgument('use_model', default_value='false'),
        DeclareLaunchArgument('model_dir', default_value='models/current',
                              description='model.onnx, meta.json 폴더. 레포 루트 기준 또는 절대 경로'),
        node('perception', 'lane_detector',
             extra_params=[{'calib_file': PathJoinSubstitution([config, 'ost.yaml'])}],
             remappings=[('/image_raw', LaunchConfiguration('image_topic'))]),
        node('perception', 'lane_model',
             extra_params=[{'model_dir': ParameterValue(
                 LaunchConfiguration('model_dir'), value_type=str)}],
             condition=IfCondition(LaunchConfiguration('use_model'))),
        node('control', 'wall_follow'),
        node('control', 'gap_follow'),
        node('control', 'lane_follow'),
        node('mode_manager', 'mode_manager',
             extra_params=[{'force_mode': LaunchConfiguration('force_mode'),
                            'use_global_path': ParameterValue(
                                LaunchConfiguration('use_global_path'), value_type=bool)}]),
    ])
