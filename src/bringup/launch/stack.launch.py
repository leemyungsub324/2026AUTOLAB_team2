"""우리 노드를 띄운다. 드라이버는 띄우지 않는다.

    ros2 launch bringup stack.launch.py profile:=sim force_mode:=GAP

profile: safe | fast | sim | autolab. autolab 은 f1sim_ms 의 시연 트랙 시뮬레이터 (autolab_sim_launch.py, 가상 카메라 포함).
mount_tf: 시뮬레이터에서 true. 실차는 drivers.launch.py 가 base_link → 센서 TF 를 낸다. 파라미터는 safe.yaml 위에 <profile>.yaml 을 덮어쓴다.
force_mode: AUTO | LANE | WALL | GAP. 고정하면 제어기 하나만 시험할 수 있고 AEB는 그대로 동작한다.
wall_follow, gap_follow 는 local_grid 의 /scan_int (LiDAR + 카메라 테이프)를 본다. AEB 는 /scan_filtered 만 본다.
use_model: true 면 waypoint 모델 노드(lane_model)도 띄우고 lane_follow 가 모델을 쓴다.
    model_dir 에 model.onnx 와 meta.json 이 있어야 한다. false(기본값)면 차선 구간을 고전 검출만으로 달린다.
monitor: true 면 lane_model 을 띄우고 mode_manager 의 차선 감시를 켠다 (docs/lane_monitor.md).
    lane_follow 의 모델 사용은 use_model 만 따른다. monitor:=true use_model:=false 가 "모델을 감시용으로만" 쓰는 조합이다.
    모델 폴더가 없으면 lane_model 만 죽고 나머지는 그대로 돈다. 감시는 판단 불가(NaN)로 아무것도 하지 않는다.

노드는 터미널 설정과 상관없이 ROS_DOMAIN_ID=2 로 뜬다. 시뮬레이터와 ros2 topic 을 쓰는 터미널은
export ROS_DOMAIN_ID=2 를 먼저 해야 서로 보인다.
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
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mount = load_mount(os.path.join(get_package_share_directory('bringup'), 'config'))
    with_mount_tf = IfCondition(LaunchConfiguration('mount_tf'))
    use_model = LaunchConfiguration('use_model')
    monitor = LaunchConfiguration('monitor')
    # lane_model 은 lane_follow 가 쓰거나(use_model) 감시가 쓸 때(monitor) 띄운다.
    with_model = IfCondition(PythonExpression(
        ["'", use_model, "'.lower() == 'true' or '", monitor, "'.lower() == 'true'"]))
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
        # 실차는 drivers.launch.py 가 base_link → laser, camera TF 를 낸다. 시뮬레이터에서는 true.
        DeclareLaunchArgument('mount_tf', default_value='false'),
        static_tf('static_tf_laser', mount['laser_frame'], sensor_pose(mount, 'laser'),
                  condition=with_mount_tf),
        static_tf('static_tf_camera', mount['camera_frame'], sensor_pose(mount, 'camera'),
                  condition=with_mount_tf),
        DeclareLaunchArgument('force_mode', default_value='AUTO'),
        # 카메라 드라이버의 실제 토픽은 <노드 이름>/image_raw 다. drivers.launch.py 참고.
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        node('perception', 'scan_filter'),
        DeclareLaunchArgument('use_model', default_value='false'),
        DeclareLaunchArgument('monitor', default_value='false'),
        DeclareLaunchArgument('model_dir', default_value='models/current',
                              description='model.onnx, meta.json 폴더. 레포 루트 기준 또는 절대 경로'),
        node('perception', 'lane_detector',
             extra_params=[{'calib_file': PathJoinSubstitution([config, 'ost.yaml'])}],
             remappings=[('/image_raw', LaunchConfiguration('image_topic'))]),
        node('perception', 'lane_model',
             extra_params=[{'model_dir': ParameterValue(
                 LaunchConfiguration('model_dir'), value_type=str)}],
             condition=with_model),
        # LiDAR + 카메라 테이프 → /scan_int (360°). WALL 과 GAP 은 이것을 본다.
        # AEB 와 장애물 판단(mode_manager)은 실제 LiDAR /scan_filtered 를 그대로 본다.
        node('local_grid', 'local_grid'),
        node('control', 'wall_follow', remappings=[('/scan_filtered', '/scan_int')]),
        node('control', 'gap_follow', remappings=[('/scan_filtered', '/scan_int')]),
        # safe.yaml 의 lane_follow.use_model 을 launch 인자로 덮어쓴다. 감시용으로 모델을 띄워도 따라가지 않게.
        node('control', 'lane_follow',
             extra_params=[{'use_model': ParameterValue(use_model, value_type=bool)}]),
        node('mode_manager', 'mode_manager',
             extra_params=[{'force_mode': LaunchConfiguration('force_mode'),
                            'monitor_enable': ParameterValue(monitor, value_type=bool)}]),
    ])
