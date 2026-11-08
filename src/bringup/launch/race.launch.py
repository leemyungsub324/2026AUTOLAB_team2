"""실차 전체: 드라이버 + 우리 노드.

    ros2 launch bringup race.launch.py profile:=safe motor:=a camera_serial:=12345678

자율주행은 조이스틱 RB를 누르고 있는 동안에만 차로 전달된다. 손을 떼면 멈춘다.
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
        DeclareLaunchArgument('profile', default_value='safe', description='safe | fast'),
        DeclareLaunchArgument('force_mode', default_value='AUTO'),
        DeclareLaunchArgument('motor', default_value='a', description='a | b'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('camera_serial', default_value=''),
        include('drivers.launch.py', 'motor', 'use_camera', 'camera_serial'),
        include('stack.launch.py', 'profile', 'force_mode'),
    ])
