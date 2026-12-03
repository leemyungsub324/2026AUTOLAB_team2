"""/scan_filtered → /path_wall. 알고리즘은 core/wall.py 에 있다."""
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from local_planner.core.wall import WallParams, plan_walls
from local_planner.ros_utils import make_path
from msgs.msg import LocalPath
from perception.ros_utils import load_params, scan_to_numpy, spin_node


class WallPlannerNode(Node):

    def __init__(self):
        super().__init__('wall_planner', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, WallParams)
        self.pub = self.create_publisher(LocalPath, '/path_wall', 10)
        self.create_subscription(
            LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        ranges, angles = scan_to_numpy(msg)
        self.pub.publish(make_path(msg.header, *plan_walls(ranges, angles, self.p)))


def main():
    spin_node(WallPlannerNode)


if __name__ == '__main__':
    main()
