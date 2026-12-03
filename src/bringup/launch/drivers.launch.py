"""차량 드라이버를 띄운다: TEA, 카메라, VESC, ackermann_mux, 조이스틱, static TF.

    ros2 launch bringup drivers.launch.py   (카메라 시리얼 기본값 25320907, 다른 카메라면 camera_serial:=번호)

rosbag 수집처럼 자율주행 없이 수동으로 달릴 때는 이 파일만 띄운다.
조이스틱: 아무것도 안 누름 = 정지, LB(4번) = 수동 주행, RB(5번) = 자율주행 허용.
노드는 터미널 설정과 상관없이 ROS_DOMAIN_ID=2 로 뜬다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from bringup.domain import ROS_DOMAIN_ID
from bringup.mount import load_mount, sensor_pose
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# 노드 파라미터가 아니라 launch 동작이라 yaml 대신 여기에 둔다.
LIDAR_RESPAWN_DELAY_S = 2.0

def static_tf(name, child_frame, pose):
    args = []
    for key, value in pose.items():
        args += [f'--{key}', str(value)]
    args += ['--frame-id', 'base_link', '--child-frame-id', child_frame]
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                arguments=args)


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('bringup'), 'config')
    mount = load_mount(config_dir)

    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    vesc_params = [
        PathJoinSubstitution([config, 'vesc.yaml']),
        PathJoinSubstitution([config, ['motor_', LaunchConfiguration('motor'), '.yaml']]),
    ]
    joy_params = [PathJoinSubstitution([config, 'joy_teleop.yaml'])]
    blackfly_s = PathJoinSubstitution(
        [FindPackageShare('spinnaker_camera_driver'), 'config', 'blackfly_s.yaml'])

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('motor', default_value='3300',
                              description='3300 | 4100 (kV, 모터별 게인)'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('rb_toggle', default_value='true',
                              description='true: RB 한 번 누르면 자율 ON/OFF. false: RB 누르는 동안만 자율'),
        DeclareLaunchArgument('camera_serial', default_value='25320907',
                              description='카메라 시리얼. 기본값은 이 차의 FLIR. 다른 카메라면 아무 값을 넣어 드라이버 오류 메시지로 확인'),

        # LiDAR. /scan 을 best-effort로 낸다.
        # 시동 직후 깨진 패킷("Checksum error" 뒤 "YdDataStream: read past end of buffer")에
        # SDK 가 죽는 일이 가끔 있어서, 죽으면 LIDAR_RESPAWN_DELAY_S 뒤 다시 띄운다.
        # 그 사이 /scan 이 끊기면 mode_manager 가 STOP 한다.
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', output='screen',
             respawn=True, respawn_delay=LIDAR_RESPAWN_DELAY_S,
             parameters=[PathJoinSubstitution([config, 'tea.yaml'])]),

        # 카메라. 토픽은 /flir_camera/image_raw 다.
        Node(package='spinnaker_camera_driver', executable='camera_driver_node',
             name='flir_camera', output='screen',
             condition=IfCondition(LaunchConfiguration('use_camera')),
             parameters=[
                 PathJoinSubstitution([config, 'camera.yaml']),
                 {'parameter_file': blackfly_s,
                  'serial_number': ParameterValue(
                      LaunchConfiguration('camera_serial'), value_type=str)},
             ]),

        # VESC. /ackermann_cmd → 모터와 서보, 그리고 /odom 발행.
        Node(package='vesc_driver', executable='vesc_driver_node', name='vesc_driver_node',
             output='screen', parameters=vesc_params),
        Node(package='vesc_ackermann', executable='ackermann_to_vesc_node',
             name='ackermann_to_vesc_node', output='screen', parameters=vesc_params),
        Node(package='vesc_ackermann', executable='vesc_to_odom_node',
             name='vesc_to_odom_node', output='screen', parameters=vesc_params),

        # /drive(자율) 와 /teleop(조이스틱) 중 하나를 골라 /ackermann_cmd 로 보낸다.
        Node(package='ackermann_mux', executable='ackermann_mux', name='ackermann_mux',
             output='screen', parameters=[PathJoinSubstitution([config, 'mux.yaml'])]),

        Node(package='joy', executable='joy_node', name='joy', parameters=joy_params),
        # rb_toggle:=true  → RB 한 번에 자율 ON, 다시 누르면 OFF (mode_manager/joy_toggle)
        # rb_toggle:=false → RB 를 누르고 있는 동안만 자율 (joy_teleop 데드맨)
        Node(package='mode_manager', executable='joy_toggle', name='joy_toggle',
             output='screen', parameters=joy_params,
             condition=IfCondition(LaunchConfiguration('rb_toggle'))),
        Node(package='joy_teleop', executable='joy_teleop', name='joy_teleop',
             parameters=joy_params,
             condition=UnlessCondition(LaunchConfiguration('rb_toggle'))),

        static_tf('static_tf_laser', mount['laser_frame'], sensor_pose(mount, 'laser')),
        static_tf('static_tf_camera', mount['camera_frame'], sensor_pose(mount, 'camera')),
    ])
