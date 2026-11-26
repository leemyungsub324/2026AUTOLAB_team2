"""launch 파일이 같이 쓰는 보조 함수. (launch_ros 가 필요해서 mount.py 와 나눴다. 테스트는 mount.py 만 쓴다.)"""
from launch_ros.actions import Node


def static_tf(name, child_frame, pose, **kwargs):
    """base_link → child_frame static TF 노드. pose 는 mount.sensor_pose 의 결과."""
    args = []
    for key, value in pose.items():
        args += [f'--{key}', str(value)]
    args += ['--frame-id', 'base_link', '--child-frame-id', child_frame]
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                arguments=args, **kwargs)
