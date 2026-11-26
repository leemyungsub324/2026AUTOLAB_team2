"""/global_trajectory + TF(map → base_link) → /drive_track, /track_status. 계산은 core/track.py."""
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros

from control.core.track import (TrackParams, camera_deviation, path_blocked, track_command,
                                within)
from control.ros_utils import make_drive
from msgs.msg import LaneState, TrackStatus, Trajectory
from perception.ros_utils import load_params, scan_to_numpy, spin_node

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


class TrackFollowNode(Node):

    def __init__(self):
        super().__init__('track_follow', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, TrackParams)
        self.path = None
        self.hint = None
        self.speed = 0.0
        self.scan_car = np.empty((0, 2))
        self.lane = (np.empty(0), np.empty(0), -np.inf)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive_track', 10)
        self.status_pub = self.create_publisher(TrackStatus, '/track_status', 10)
        self.create_subscription(Trajectory, '/global_trajectory', self.on_path, LATCHED)
        self.create_subscription(Odometry, self.p.odom_topic,
                                 lambda m: setattr(self, 'speed', m.twist.twist.linear.x),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(LaneState, '/lane_state', self.on_lane, 10)
        self.create_timer(1.0 / self.p.control_rate_hz, self.on_timer)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_path(self, msg):
        xy = np.column_stack([msg.x, msg.y])
        total = msg.s[-1] + float(np.hypot(*(xy[0] - xy[-1])))
        self.path = (xy, np.asarray(msg.s), total, np.asarray(msg.v))

    def on_scan(self, msg):
        try:   # 경로 막힘 판단용: 실제 LiDAR 점을 base_link 좌표로
            t = self.tf.lookup_transform('base_link', msg.header.frame_id, Time()).transform.translation
        except tf2_ros.TransformException:
            return
        ranges, angles = scan_to_numpy(msg)
        ok = np.isfinite(ranges)
        self.scan_car = np.column_stack([t.x + ranges[ok] * np.cos(angles[ok]),
                                         t.y + ranges[ok] * np.sin(angles[ok])])

    def on_lane(self, msg):
        if msg.valid:
            self.lane = (np.asarray(msg.x), np.asarray(msg.y), self.now_s())

    def on_timer(self):
        status = TrackStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        try:
            tf = self.tf.lookup_transform(self.p.map_frame, self.p.base_frame, Time()).transform
        except tf2_ros.TransformException:
            tf = None
        if self.path is None or tf is None:
            self.status_pub.publish(status)   # valid = False: 측위나 경로가 아직 없다
            return
        pose = (tf.translation.x, tf.translation.y, yaw_of(tf.rotation))
        try:
            out = track_command(*self.path, pose, self.speed, self.hint, self.p)
        except NotImplementedError as error:   # pure_pursuit 이 아직 stub. mode_manager 는 REACTIVE 로 간다
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            self.status_pub.publish(status)
            return
        self.hint = out['index']
        lane_fresh = self.now_s() - self.lane[2] <= self.p.lane_timeout_s
        status.valid, status.index, status.s = True, out['index'], out['s']
        status.lateral_error = out['lateral_error']
        status.camera_dev = (camera_deviation(self.lane[0], self.lane[1], out['ahead'])
                             if lane_fresh else float('nan'))
        status.path_blocked = path_blocked(self.scan_car, within(out['ahead'], self.p.blocked_ahead_m),
                                           self.p.blocked_half_width_m)
        self.status_pub.publish(status)
        self.drive_pub.publish(make_drive(status.header.stamp, out['steer'], out['speed']))


def main():
    spin_node(TrackFollowNode)


if __name__ == '__main__':
    main()
