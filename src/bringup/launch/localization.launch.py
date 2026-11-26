"""측위: 저장한 Cartographer 지도에서 위치만 찾는다 (map → odom TF). /loc_quality 로 품질을 낸다.

    ros2 launch bringup localization.launch.py map:=track1
    ros2 launch bringup localization.launch.py map:=track1 bag:=$HOME/2026AUTOLAB_bags/lap2   # bag 으로 확인

지도는 레포 루트의 maps/<map>/<map>.pbstream (측위) 와 <map>.yaml (화면, 품질 계산). 레포 루트에서 실행한다.
측위는 원본 지도를 쓴다. planner 전용 맵(<map>_planner.*)은 여기 쓰지 않는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from bringup.domain import ROS_DOMAIN_ID
from bringup.launch_utils import static_tf
from bringup.mount import load_mount, sensor_pose
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

BAG_TOPICS = ['/scan', '/odom', '/sensors/imu/raw', '/flir_camera/image_raw']


def generate_launch_description():
    share = get_package_share_directory('bringup')
    mount = load_mount(os.path.join(share, 'config'))
    config = PathJoinSubstitution([FindPackageShare('bringup'), 'config'])
    name = LaunchConfiguration('map')
    bag = LaunchConfiguration('bag')
    from_bag = PythonExpression(["'", bag, "' != ''"])
    sim_time = {'use_sim_time': from_bag}
    map_dir = PathJoinSubstitution([os.getcwd(), 'maps', name])
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),
        DeclareLaunchArgument('map', description='maps/ 아래 지도 이름'),
        DeclareLaunchArgument('bag', default_value=''),
        DeclareLaunchArgument('imu', default_value='false'),
        DeclareLaunchArgument('with_scan_filter', default_value='false',
                              description='bag 재생이거나 stack 없이 띄울 때 true'),
        ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '--topics'] + BAG_TOPICS,
                       output='screen', condition=IfCondition(from_bag)),
        static_tf('static_tf_laser', mount['laser_frame'], sensor_pose(mount, 'laser'),
                  parameters=[sim_time], condition=IfCondition(from_bag)),
        Node(package='perception', executable='scan_filter_node', name='scan_filter', output='screen',
             parameters=[PathJoinSubstitution([config, 'safe.yaml']), sim_time],
             condition=IfCondition(PythonExpression(
                 ["'", bag, "' != '' or '", LaunchConfiguration('with_scan_filter'), "' == 'true'"]))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('bringup'), 'launch', 'state_estimation.launch.py'])),
            launch_arguments={'imu': LaunchConfiguration('imu'), 'use_sim_time': from_bag}.items()),
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen', parameters=[sim_time],
             arguments=['-configuration_directory', os.path.join(share, 'config', 'cartographer'),
                        '-configuration_basename', 'team2_2d_loc.lua',
                        '-load_state_filename', PathJoinSubstitution([map_dir, [name, '.pbstream']])],
             remappings=[('scan', '/scan_filtered'), ('odom', '/odometry/filtered')]),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': PathJoinSubstitution([map_dir, [name, '.yaml']])}, sim_time]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             parameters=[{'autostart': True, 'node_names': ['map_server']}, sim_time]),
        Node(package='planner', executable='loc_quality_node', name='loc_quality', output='screen',
             parameters=[PathJoinSubstitution([config, 'safe.yaml']), sim_time]),
    ])
