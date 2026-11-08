"""모든 노드가 같이 쓰는 ROS 보조 함수. 알고리즘은 여기 넣지 않는다."""
from dataclasses import fields

import numpy as np
import rclpy


def spin_node(node_cls):
    """노드를 만들어 돌린다. Ctrl-C로 끝낼 때 traceback을 남기지 않는다."""
    rclpy.init()
    node = node_cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def load_params(node, params_cls):
    """YAML에서 온 ROS 파라미터로 core의 파라미터 dataclass를 채운다.

    노드는 automatically_declare_parameters_from_overrides=True 로 만들어야 한다.
    YAML에 값이 없으면 시작할 때 ParameterNotDeclaredException 으로 바로 멈춘다.
    코드에 기본값을 두지 않으므로 YAML이 유일한 값의 출처다.
    """
    values = {f.name: node.get_parameter(f.name).value for f in fields(params_cls)}
    return params_cls(**values)


def scan_to_numpy(msg):
    """LaserScan 메시지를 (ranges, angles) numpy 배열로 바꾼다."""
    ranges = np.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
    return ranges, angles
