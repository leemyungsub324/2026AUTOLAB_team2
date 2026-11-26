"""매핑: Cartographer 2D (기본) 또는 slam_toolbox 로 지도를 만든다. 입력은 실제 LiDAR(/scan_filtered)만.

차에서 (드라이버는 따로 띄운다):
    ros2 launch bringup mapping.launch.py
bag 으로 (all 프리셋, /scan 과 /odom 필요):
    ros2 launch bringup mapping.launch.py bag:=$HOME/2026AUTOLAB_bags/lap1
slam_toolbox 로 비교:
    ros2 launch bringup mapping.launch.py bag:=... slam:=slam_toolbox

한 바퀴(루프가 닫힐 때까지) 천천히 돈 뒤 scripts/save_map.sh <이름> 으로 저장한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from bringup.domain import ROS_DOMAIN_ID
from bringup.launch_utils import static_tf
from bringup.mount import load_mount, sensor_pose
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

BAG_TOPICS = ['/scan', '/odom', '/sensors/imu/raw']


def generate_launch_description():
    share = get_package_share_directory('bringup')
    mount = load_mount(os.path.join(share, 'config'))
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    bag = LaunchConfiguration('bag')
    from_bag = PythonExpression(["'", bag, "' != ''"])
    sim_time = {'use_sim_time': from_bag}
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('slam', default_value='cartographer', description='cartographer | slam_toolbox'),
        DeclareLaunchArgument('bag', default_value='', description='비우면 실시간(차). bag 폴더면 재생'),
        DeclareLaunchArgument('imu', default_value='false'),
        # bag 재생: 센서 토픽만 (기록된 /drive 가 차로 나가지 않게), 장착 TF, scan_filter
        ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '--topics'] + BAG_TOPICS,
                       output='screen', condition=IfCondition(from_bag)),
        static_tf('static_tf_laser', mount['laser_frame'], sensor_pose(mount, 'laser'),
                  parameters=[sim_time], condition=IfCondition(from_bag)),
        Node(package='perception', executable='scan_filter_node', name='scan_filter', output='screen',
             parameters=[PathJoinSubstitution([config, 'safe.yaml']), sim_time]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('bringup'), 'launch', 'state_estimation.launch.py'])),
            launch_arguments={'imu': LaunchConfiguration('imu'), 'use_sim_time': from_bag}.items()),
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen', parameters=[sim_time],
             arguments=['-configuration_directory', os.path.join(share, 'config', 'cartographer'),
                        '-configuration_basename', 'team2_2d.lua'],
             remappings=[('scan', '/scan_filtered'), ('odom', '/odometry/filtered')],
             condition=LaunchConfigurationEquals('slam', 'cartographer')),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', parameters=[sim_time],
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
             condition=LaunchConfigurationEquals('slam', 'cartographer')),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[PathJoinSubstitution([config, 'slam_toolbox.yaml']), sim_time],
             condition=LaunchConfigurationEquals('slam', 'slam_toolbox')),
    ])
