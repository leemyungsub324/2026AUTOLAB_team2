"""/scan_filtered + /tape_points + /odom → /scan_int, /local_grid. 알고리즘은 core/grid.py 에 있다."""
import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
import tf2_ros

from local_grid.core.grid import LocalGrid, LocalGridParams
from perception.ros_utils import cloud_to_points, load_params, scan_to_numpy, spin_node


def stamp_s(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


class LocalGridNode(Node):

    def __init__(self):
        super().__init__('local_grid', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LocalGridParams)
        self.core = None   # LiDAR 위치(static TF)를 알아야 만든다
        self.last_scan_t = -np.inf
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_int', qos_profile_sensor_data)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/local_grid', 1)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/tape_points', self.on_tape, 10)
        self.create_subscription(Odometry, self.p.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / self.p.fallback_rate_hz, self.on_timer)

    def ready(self):
        if self.core is None:
            try:
                t = self.tf.lookup_transform('base_link', self.p.output_frame, Time())
            except tf2_ros.TransformException:
                self.get_logger().warning('base_link → LiDAR TF 를 기다린다', throttle_duration_sec=2.0)
                return False
            self.core = LocalGrid(self.p, (t.transform.translation.x, t.transform.translation.y))
        return True

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))
        if self.ready():
            pos = msg.pose.pose.position
            self.core.add_odom(stamp_s(msg.header.stamp), (pos.x, pos.y, yaw))

    def on_tape(self, msg):
        if self.ready():
            points, ids = cloud_to_points(msg)
            self.core.add_tape(points, ids, stamp_s(msg.header.stamp),
                               self.get_clock().now().nanoseconds * 1e-9)

    def on_scan(self, msg):
        if not self.ready():
            return
        t = stamp_s(msg.header.stamp)
        self.last_scan_t = self.get_clock().now().nanoseconds * 1e-9
        ranges, angles = scan_to_numpy(msg)
        self.core.add_lidar(ranges, angles, t)
        self.publish(msg.header.stamp, t, ranges, angles, msg.angle_increment)

    def on_timer(self):
        # LiDAR 가 없을 때(카메라만 있는 bag 재생)도 테이프 벽을 볼 수 있게 한다.
        now = self.get_clock().now()
        if self.ready() and now.nanoseconds * 1e-9 - self.last_scan_t > self.p.lidar_timeout_s:
            self.publish(now.to_msg(), now.nanoseconds * 1e-9, None, None,
                         np.radians(self.p.fallback_angle_inc_deg))

    def publish(self, stamp, t, ranges, angles, inc):
        n = int(round(2.0 * np.pi / inc))
        out = LaserScan()
        out.header.stamp, out.header.frame_id = stamp, self.p.output_frame
        out.angle_min, out.angle_increment = -np.pi, inc
        out.angle_max = -np.pi + (n - 1) * inc
        out.range_min, out.range_max = 0.0, self.p.range_max
        out.ranges = self.core.scan(t, ranges, angles, -np.pi, inc, n).astype(np.float32).tolist()
        self.scan_pub.publish(out)
        if self.grid_pub.get_subscription_count() > 0:   # rviz 가 볼 때만
            self.grid_pub.publish(self.grid_msg(stamp, t))

    def grid_msg(self, stamp, t):
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
        msg.info.resolution = self.p.res_m
        msg.info.width = msg.info.height = int(round(self.p.size_m / self.p.res_m))
        msg.info.origin.position.x = msg.info.origin.position.y = -self.p.size_m / 2.0
        msg.data = self.core.grid(t).ravel().tolist()
        return msg


def main():
    spin_node(LocalGridNode)


if __name__ == '__main__':
    main()
