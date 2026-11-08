"""/scan_filtered → /drive_wall. 알고리즘은 core/wall.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from control.core.wall import PID, WallParams, follow_walls
from control.ros_utils import make_drive
from perception.ros_utils import load_params, scan_to_numpy, spin_node


class WallFollowNode(Node):

    def __init__(self):
        super().__init__('wall_follow', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, WallParams)
        self.pid = PID(self.p.kp, self.p.ki, self.p.kd, self.p.i_limit)
        self.last_stamp = None
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive_wall', 10)
        self.create_subscription(
            LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp

        ranges, angles = scan_to_numpy(msg)
        steer, speed = follow_walls(ranges, angles, self.pid, dt, self.p)
        self.pub.publish(make_drive(self.get_clock().now().to_msg(), steer, speed))


def main():
    spin_node(WallFollowNode)


if __name__ == '__main__':
    main()
