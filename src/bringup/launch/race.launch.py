"""실차 전체: 드라이버 + 우리 노드.

    ros2 launch bringup race.launch.py   (기본 profile:=fast planner:=dwa. 카메라 시리얼 기본값 25320907, 다른 카메라면 camera_serial:=번호)
    ros2 launch bringup race.launch.py course:=cw                              # + 코스 기억
    ros2 launch bringup race.launch.py profile:=safe planner:=wall_gap         # 12/8 이전 기본 (검증된 느린 조합)
    ros2 launch bringup race.launch.py profile:=super_fast course:=cw          # fast 위에 최고속 4.0 (모터 튜닝 뒤에만)

자율주행은 조이스틱 RB 를 한 번 누르면 켜지고 다시 누르면 꺼진다 (joy_toggle). LB 는 수동이며 자율도 끈다.
rb_toggle:=false 면 옛 방식(RB 를 누르고 있는 동안만 자율).
drivers.launch.py 와 stack.launch.py 가 각각 ROS_DOMAIN_ID=2 를 지정한다. 자세한 절차는 FULLSTACK.md.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(file_name, *arg_names):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('bringup'), 'launch', file_name])),
        launch_arguments={name: LaunchConfiguration(name) for name in arg_names}.items(),
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='fast', description='fast | safe | super_fast'),
        DeclareLaunchArgument('force_mode', default_value='AUTO'),
        DeclareLaunchArgument('use_model', default_value='false',
                              description='true 면 waypoint 모델도 쓴다'),
        DeclareLaunchArgument('model_dir', default_value='models/current'),
        DeclareLaunchArgument('planner', default_value='dwa', description='dwa | wall_gap'),
        DeclareLaunchArgument('course', default_value='none', description='none | ccw | cw (planner:=dwa 일 때)'),
        DeclareLaunchArgument('motor', default_value='3300', description='3300 | 4100 (kV)'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('camera_serial', default_value='25320907',
                              description='카메라 시리얼. 기본값은 이 차의 FLIR'),
        DeclareLaunchArgument('rb_toggle', default_value='true',
                              description='true: RB 한 번 누르면 자율 ON/OFF. false: RB 누르는 동안만 자율'),
        include('drivers.launch.py', 'motor', 'use_camera', 'camera_serial', 'rb_toggle'),
        include('stack.launch.py', 'profile', 'force_mode', 'use_model', 'model_dir', 'planner', 'course'),
    ])
