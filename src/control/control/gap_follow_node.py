"""/scan_filtered → /drive_gap. 알고리즘은 core/gap.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from control.core.gap import GapParams, follow_gap
from control.ros_utils import make_drive
from perception.ros_utils import load_params, scan_to_numpy, spin_node


class GapFollowNode(Node):

    def __init__(self):
        super().__init__('gap_follow', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, GapParams)
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive_gap', 10)
        self.create_subscription(
            LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        ranges, angles = scan_to_numpy(msg)
        steer, speed = follow_gap(ranges, angles, self.p)
        self.pub.publish(make_drive(self.get_clock().now().to_msg(), steer, speed))


def main():
    spin_node(GapFollowNode)


if __name__ == '__main__':
    main()
