"""/map + /scan_filtered + TF(map → base_link → laser) → /loc_quality (0~1). 계산은 core/quality.py."""
import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
import tf2_ros

from perception.ros_utils import load_params, scan_to_numpy, spin_node
from planner.core.quality import LocQualityParams, overlap_ratio, scan_to_map, wall_mask

MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
OCCUPIED = 65   # OccupancyGrid 값이 이 이상이면 벽 (map_server occupied_thresh 0.65)


def yaw_of(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


class LocQualityNode(Node):

    def __init__(self):
        super().__init__('loc_quality', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LocQualityParams)
        self.walls = None
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.pub = self.create_publisher(Float32, '/loc_quality', 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)

    def on_map(self, msg):
        occ = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width) >= OCCUPIED
        self.res = msg.info.resolution
        self.origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.walls = wall_mask(occ, int(round(self.p.tol_m / self.res)))

    def laser_pose(self, frame):
        """map 에서의 LiDAR (x, y, yaw). map → base_frame 과 base_link → LiDAR 를 이어 붙인다."""
        base = self.tf.lookup_transform(self.p.map_frame, self.p.base_frame, Time()).transform
        mount = self.tf.lookup_transform('base_link', frame, Time()).transform.translation
        yaw = yaw_of(base.rotation)
        c, s = np.cos(yaw), np.sin(yaw)
        return (base.translation.x + c * mount.x - s * mount.y,
                base.translation.y + s * mount.x + c * mount.y, yaw)

    def on_scan(self, msg):
        if self.walls is None:
            return
        try:
            pose = self.laser_pose(msg.header.frame_id)
        except tf2_ros.TransformException:
            self.pub.publish(Float32(data=float('nan')))   # 측위가 아직 없다
            return
        ranges, angles = scan_to_numpy(msg)
        points = scan_to_map(ranges, angles, pose, self.p.range_max_m)
        self.pub.publish(Float32(data=overlap_ratio(points, self.walls, self.origin, self.res)))


def main():
    spin_node(LocQualityNode)


if __name__ == '__main__':
    main()
