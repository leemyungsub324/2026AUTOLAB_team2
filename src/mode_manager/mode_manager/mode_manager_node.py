"""제어기 명령 중 하나를 골라 /drive 로 내보낸다. 판단 로직은 core/manager.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from mode_manager.core.fsm import Mode
from mode_manager.core.manager import ManagerParams, ModeManager
from msgs.msg import LaneState, TrackStatus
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
        self.create_subscription(LaneState, '/lane_state', self.on_lane, 10)
        self.create_subscription(Odometry, p.odom_topic, self.on_odom, sensor_qos)
        # 맵 경로 추종 (use_global_path). 꺼져 있어도 구독은 한다. 값은 race.py 만 쓴다.
        self.create_subscription(
            Float32, '/loc_quality', lambda m: self.core.on_loc_quality(m.data, self.now()), 10)
        self.create_subscription(TrackStatus, '/track_status', self.on_track_status, 10)
        for source, topic in ((Mode.WALL, '/drive_wall'), (Mode.GAP, '/drive_gap'),
                              (Mode.LANE, '/drive_lane'), (Mode.GB_TRACK, '/drive_track')):
            self.create_subscription(
                AckermannDriveStamped, topic,
                lambda msg, source=source: self.on_command(source, msg), 10)
        self.create_timer(1.0 / p.watchdog_rate_hz, self.on_timer)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        ranges, angles = scan_to_numpy(msg)
        self.core.on_scan(ranges, angles, self.now())

    def on_lane(self, msg):
        self.core.on_lane(msg.valid, self.now())

    def on_track_status(self, msg):
        self.core.on_track_status(
            msg.valid, msg.lateral_error, msg.camera_dev, msg.path_blocked, self.now())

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
        elif self.core.race is not None and out.mode != Mode.GB_TRACK:
            self.get_logger().info(
                f'REACTIVE: {self.core.race.reason}', throttle_duration_sec=LOG_THROTTLE_S)


def main():
    spin_node(ModeManagerNode)


if __name__ == '__main__':
    main()
