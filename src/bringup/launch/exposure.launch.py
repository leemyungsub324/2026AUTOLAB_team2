"""노출 제어 노드 하나만 띄운다. 다른 launch 는 건드리지 않는다.

    export ROS_DOMAIN_ID=2
    ros2 launch bringup exposure.launch.py   (카메라 드라이버가 먼저 떠 있어야 한다)

카메라 노드(/flir_camera)의 exposure_time 파라미터를 천천히 바꾼다. 값은 config/exposure.yaml.
노드는 터미널 설정과 상관없이 ROS_DOMAIN_ID=2 로 뜬다. /drive, /autonomy 는 내보내지 않는다.
"""
from bringup.domain import ROS_DOMAIN_ID
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config', 'exposure.yaml'])
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        Node(package='perception', executable='exposure_node', name='exposure_control',
             output='screen', parameters=[config],
             remappings=[('/image_raw', LaunchConfiguration('image_topic'))]),
    ])
