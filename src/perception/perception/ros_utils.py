"""모든 노드가 같이 쓰는 ROS 보조 함수. 알고리즘은 여기 넣지 않는다."""
from dataclasses import fields

import numpy as np
import rclpy
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

# /tape_points 의 필드. blob 은 core/tape.py 의 덩어리 번호다 (local_grid 가 덩어리 단위로 거른다).
TAPE_FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
               for i, n in enumerate(('x', 'y', 'z', 'blob'))]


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


def points_to_cloud(points, blob_ids, stamp, frame_id):
    """(N, 2) 지면 점과 덩어리 번호 → PointCloud2 (z = 0)."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    rows = np.column_stack([points, np.zeros(len(points), np.float32),
                            np.asarray(blob_ids, dtype=np.float32)])
    return point_cloud2.create_cloud(Header(stamp=stamp, frame_id=frame_id), TAPE_FIELDS, rows)


def cloud_to_points(msg):
    """/tape_points → ((N, 2) 점, (N,) 덩어리 번호)."""
    data = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'blob'))
    data = np.asarray(data, dtype=float).reshape(-1, 3)
    return data[:, :2], data[:, 2].astype(int)
