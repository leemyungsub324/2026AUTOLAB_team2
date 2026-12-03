"""/scan_filtered → /path_gap. 알고리즘은 core/gap.py 에 있다."""
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from local_planner.core.gap import GapParams, plan_gap
from local_planner.ros_utils import make_path
from msgs.msg import LocalPath
from perception.ros_utils import load_params, scan_to_numpy, spin_node


class GapPlannerNode(Node):

    def __init__(self):
        super().__init__('gap_planner', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, GapParams)
        self.pub = self.create_publisher(LocalPath, '/path_gap', 10)
        self.create_subscription(
            LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        ranges, angles = scan_to_numpy(msg)
        self.pub.publish(make_path(msg.header, *plan_gap(ranges, angles, self.p)))


def main():
    spin_node(GapPlannerNode)


if __name__ == '__main__':
    main()
