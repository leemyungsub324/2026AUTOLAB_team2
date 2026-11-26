"""상태 추정: robot_localization EKF 로 VESC odom (+ IMU) 를 합쳐 odom → base_link TF 와 /odometry/filtered 를 낸다.

    ros2 launch bringup state_estimation.launch.py            # odom 만 (기본)
    ros2 launch bringup state_estimation.launch.py imu:=true  # VESC IMU 도 쓴다

ForzaETH state_estimation_launch.xml 의 EKF 부분이다. IMU 를 base_link 로 돌리는 일은 mount.yaml 의
imu_on_plate 로 static TF 를 내서 robot_localization 이 하게 둔다.
먼저 docs/map_race.md 의 "odom 체크리스트" 를 끝낸다. odom 속도 부호가 틀리면 지도가 뒤집힌다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from bringup.domain import ROS_DOMAIN_ID
from bringup.launch_utils import static_tf
from bringup.mount import load_mount, sensor_pose
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mount = load_mount(os.path.join(get_package_share_directory('bringup'), 'config'))
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    imu = LaunchConfiguration('imu')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    ekf_file = PythonExpression(["'ekf_imu.yaml' if '", imu, "' == 'true' else 'ekf_odom.yaml'"])
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('imu', default_value='false', description='VESC IMU 사용'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='bag 재생이면 true'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[PathJoinSubstitution([config, ekf_file]), sim_time]),
        static_tf('static_tf_imu', mount['imu_frame'], sensor_pose(mount, 'imu'),
                  parameters=[sim_time], condition=IfCondition(imu)),
    ])
