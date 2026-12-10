"""제어기 명령 중 하나를 골라 /drive 로 내보낸다. 판단 로직은 core/manager.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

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
        self.create_subscription(LaneState, '/lane_state', self.on_lane, 10)
        self.create_subscription(Odometry, p.odom_topic, self.on_odom, sensor_qos)
        # planner:=dwa 의 코스 기억이 아는 덕트 끝까지 남은 거리. 없으면 출구를 모르는 예전 규칙으로 간다
        self.create_subscription(Float32, '/course_remaining', self.on_course, 10)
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

    def on_lane(self, msg):
        self.core.on_lane(msg.valid, self.now())

    def on_odom(self, msg):
        self.core.on_odom(msg.twist.twist.linear.x, self.now())

    def on_course(self, msg):
        self.core.on_course(msg.data, self.now())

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
        if out.reason:  # 'STOP: aeb', 'RECOVER: aeb, try 1/3', 'RECOVER: stuck, try 1/3'
            self.get_logger().warning(
                f'{out.mode.value}: {out.reason}', throttle_duration_sec=LOG_THROTTLE_S)


def main():
    spin_node(ModeManagerNode)


if __name__ == '__main__':
    main()
