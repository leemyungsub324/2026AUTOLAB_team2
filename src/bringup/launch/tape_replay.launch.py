"""녹화한 bag 으로 카메라 테이프가 /scan_int 의 벽이 되는지 rviz 에서 본다. 차 없이 노트북에서 돈다.

    export ROS_DOMAIN_ID=2
    source install/setup.bash
    ros2 launch bringup tape_replay.launch.py bag:=$HOME/2026AUTOLAB_bags/1124_2058

띄우는 것: bag 재생(--clock), static TF(mount.yaml), scan_filter, lane_detector, local_grid, rviz.
bag 의 /drive, /ackermann_cmd 는 재생하지 않는다 (차가 연결돼 있어도 움직이지 않게).
11/24 bag 은 /scan 이 없어서 테이프만 보인다. LiDAR 가 있는 bag(all 프리셋)이면 둘 다 보인다.
odom_reversed: 11/24 bag 은 /odom 부호가 뒤집혀 있어 기본 true. 부호를 고친 뒤의 bag 은 false.
"""
import os

from ament_index_python.packages import get_package_share_directory
from bringup.domain import ROS_DOMAIN_ID
from bringup.launch_utils import static_tf
from bringup.mount import load_mount, sensor_pose
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

TOPICS = ['/flir_camera/image_raw', '/odom', '/scan']


def generate_launch_description():
    share = get_package_share_directory('bringup')
    mount = load_mount(os.path.join(share, 'config'))
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    params = [PathJoinSubstitution([config, 'safe.yaml']), {'use_sim_time': True}]

    def node(package, name, extra=(), remappings=()):
        return Node(package=package, executable=name + '_node', name=name, output='screen',
                    parameters=params + list(extra), remappings=list(remappings))

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('bag', description='bag 폴더 경로'),
        DeclareLaunchArgument('rate', default_value='1.0', description='재생 속도 배율'),
        DeclareLaunchArgument('odom_reversed', default_value='true',
                              description='11/24 bag 처럼 /odom 부호가 뒤집혀 있으면 true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'), '--clock',
                            '--rate', LaunchConfiguration('rate'), '--topics'] + TOPICS,
                       output='screen'),
        static_tf('static_tf_laser', mount['laser_frame'], sensor_pose(mount, 'laser'),
                  parameters=[{'use_sim_time': True}]),
        static_tf('static_tf_camera', mount['camera_frame'], sensor_pose(mount, 'camera'),
                  parameters=[{'use_sim_time': True}]),
        node('perception', 'scan_filter'),
        node('perception', 'lane_detector',
             extra=[{'calib_file': PathJoinSubstitution([config, 'ost.yaml'])}],
             remappings=[('/image_raw', '/flir_camera/image_raw')]),
        node('local_grid', 'local_grid',
             extra=[{'odom_reversed': ParameterValue(LaunchConfiguration('odom_reversed'),
                                                     value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'config', 'tape_replay.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
