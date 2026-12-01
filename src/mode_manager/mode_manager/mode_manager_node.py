"""제어기 명령 중 하나를 골라 /drive 로 내보낸다. 판단 로직은 core/manager.py 에 있다.

monitor_enable 이면 /scan_int 와 /lane_waypoints_model 로 차선 감시를 하고 /lane_dev 를 낸다 (core/lane_monitor.py).
"""
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
import tf2_ros

from mode_manager.core.fsm import Mode
from mode_manager.core.manager import ManagerParams, ModeManager
from msgs.msg import LaneState
from perception.ros_utils import load_params, scan_to_numpy, spin_node

LOG_THROTTLE_S = 1.0
AEB_SCAN_TOPIC = '/scan_filtered'


class ModeManagerNode(Node):

    def __init__(self):
        super().__init__('mode_manager', automatically_declare_parameters_from_overrides=True)
        p = load_params(self, ManagerParams)
        self.core = ModeManager(p)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)

        sensor_qos = qos_profile_sensor_data
        # AEB와 장애물 판단은 실제 LiDAR만 본다. 일부러 파라미터로 만들지 않았다.
        # 카메라 테이프가 섞인 /scan_int 로 바꾸면 테이프 앞에서 급정거한다 (docs/interfaces.md).
        self.create_subscription(LaserScan, AEB_SCAN_TOPIC, self.on_scan, sensor_qos)
        # /scan_int 가 끊기면 LANE(백업)으로 간다. 내용은 차선 감시에만 쓴다.
        self.create_subscription(LaserScan, '/scan_int', self.on_grid, sensor_qos)
        if p.monitor_enable:
            self.tf = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf, self)
            self.dev_pub = self.create_publisher(Float32, '/lane_dev', 10)
            self.create_subscription(LaneState, '/lane_waypoints_model', self.on_model, 10)
        self.create_subscription(Odometry, p.odom_topic, self.on_odom, sensor_qos)
        for source, topic in ((Mode.WALL, '/drive_wall'), (Mode.GAP, '/drive_gap'),
                              (Mode.LANE, '/drive_lane')):
            self.create_subscription(
                AckermannDriveStamped, topic,
                lambda msg, source=source: self.on_command(source, msg), 10)
        self.create_timer(1.0 / p.watchdog_rate_hz, self.on_timer)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        ranges, angles = scan_to_numpy(msg)
        self.core.on_scan(ranges, angles, self.now())

    def on_grid(self, msg):
        if not self.core.p.monitor_enable:
            self.core.on_grid(self.now())
            return
        if self.core.laser_xy is None:
            self.read_laser_tf(msg.header.frame_id)
        ranges, angles = scan_to_numpy(msg)
        self.core.on_grid(self.now(), ranges, angles)
        self.dev_pub.publish(Float32(data=self.core.lane_dev))
        if self.core.capped:
            self.get_logger().warning(
                f'CAP: lane_dev {self.core.lane_dev:.2f} m > {self.core.p.monitor_dev_m:.2f} m',
                throttle_duration_sec=LOG_THROTTLE_S)
        if self.core.monitor_error:
            self.get_logger().error(f'차선 감시: {self.core.monitor_error}',
                                    throttle_duration_sec=LOG_THROTTLE_S)

    def read_laser_tf(self, frame):
        """local_grid 처럼 TF 가 올 때까지 다시 시도한다. 그동안 감시는 판단 불가(NaN)."""
        try:
            t = self.tf.lookup_transform('base_link', frame, Time()).transform.translation
            self.core.laser_xy = (t.x, t.y)
        except tf2_ros.TransformException:
            self.get_logger().warning(f'차선 감시: base_link → {frame} TF 를 기다린다',
                                      throttle_duration_sec=2.0)

    def on_model(self, msg):
        if msg.valid:   # 모델이 믿지 못한 출력은 버린다. 그러면 곧 오래돼서 판단 불가가 된다
            self.core.on_lane_model(np.asarray(msg.x), np.asarray(msg.y), self.now())

    def on_odom(self, msg):
        self.core.on_odom(msg.twist.twist.linear.x, self.now())

    def on_command(self, source, msg):
        if self.core.on_command(source, msg.drive.steering_angle, msg.drive.speed, self.now()):
            self.publish()  # 선택된 제어기의 명령은 기다리지 않고 바로 보낸다

    def on_timer(self):
        if self.core.republish_due(self.now()):
            self.publish()  # 명령이 끊겼을 때도 STOP 을 계속 보낸다

    def publish(self):
        out = self.core.output(self.now())
        drive = AckermannDriveStamped()
        drive.header.stamp = self.get_clock().now().to_msg()
        drive.drive.steering_angle = out.steer
        drive.drive.speed = out.speed
        self.drive_pub.publish(drive)
        self.mode_pub.publish(String(data=out.mode.value))
        if out.reason:
            self.get_logger().warning(
                f'STOP: {out.reason}', throttle_duration_sec=LOG_THROTTLE_S)


def main():
    spin_node(ModeManagerNode)


if __name__ == '__main__':
    main()
