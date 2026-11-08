"""/scan → /scan_filtered. 장착 보정은 이 노드에서만 한다."""
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from perception.core.scan_utils import ScanFilterParams, crop_fov, normalize_scan
from perception.ros_utils import load_params, scan_to_numpy, spin_node


class ScanFilterNode(Node):

    def __init__(self):
        super().__init__('scan_filter', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, ScanFilterParams)
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        # TEA 드라이버는 best-effort(SensorDataQoS)로 발행한다. 기본 QoS로 구독하면 아무것도 안 온다.
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        ranges, _ = scan_to_numpy(msg)
        ranges, angles = normalize_scan(
            ranges, msg.angle_min, msg.angle_increment,
            np.radians(self.p.yaw_offset_deg), self.p.flip,
            self.p.range_min, self.p.range_max)
        ranges, angles = crop_fov(ranges, angles, self.p.fov_deg)

        out = LaserScan()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.p.output_frame
        out.angle_min = float(angles[0])
        out.angle_max = float(angles[-1])
        out.angle_increment = float(angles[1] - angles[0])
        out.scan_time = msg.scan_time
        out.range_min = float(self.p.range_min)
        out.range_max = float(self.p.range_max)
        out.ranges = ranges.tolist()
        self.pub.publish(out)


def main():
    spin_node(ScanFilterNode)


if __name__ == '__main__':
    main()
