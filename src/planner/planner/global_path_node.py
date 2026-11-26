"""raceline.csv → /global_trajectory (msgs/Trajectory), /global_path (rviz), /global_path_speed (rviz 마커).

한 번 읽어 transient local 로 낸다. 늦게 켠 rviz 와 track_follow 도 받는다.
"""
import pathlib

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from msgs.msg import Trajectory
from perception.ros_utils import load_params, spin_node
from planner.core.quality import GlobalPathParams
from planner.map_io import load_csv

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class GlobalPathNode(Node):

    def __init__(self):
        super().__init__('global_path', automatically_declare_parameters_from_overrides=True)
        p = load_params(self, GlobalPathParams)
        t = load_csv(pathlib.Path(p.raceline_csv).expanduser())
        stamp = self.get_clock().now().to_msg()
        traj = Trajectory()
        traj.header.stamp, traj.header.frame_id = stamp, p.frame_id
        for key in ('x', 'y', 's', 'kappa', 'v'):
            setattr(traj, key, t[key].astype(float).tolist())
        path = Path()
        path.header = traj.header
        for x, y in zip(t['x'], t['y']):
            pose = PoseStamped(header=traj.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            path.poses.append(pose)
        self.create_publisher(Trajectory, '/global_trajectory', LATCHED).publish(traj)
        self.create_publisher(Path, '/global_path', LATCHED).publish(path)
        self.create_publisher(Marker, '/global_path_speed', LATCHED).publish(self.marker(traj, t['v']))
        self.get_logger().info(f'{p.raceline_csv}: {len(t["x"])}점, 한 바퀴 {t["s"][-1]:.1f} m')

    @staticmethod
    def marker(traj, v):
        m = Marker(header=traj.header, ns='speed', type=Marker.LINE_STRIP, action=Marker.ADD)
        m.scale.x = 0.05
        m.pose.orientation.w = 1.0
        norm = (v - v.min()) / max(float(np.ptp(v)), 1e-6)
        for x, y, k in zip(traj.x + traj.x[:1], traj.y + traj.y[:1], np.r_[norm, norm[:1]]):
            m.points.append(Point(x=x, y=y, z=0.02))
            m.colors.append(ColorRGBA(r=float(k), g=0.2, b=float(1 - k), a=1.0))
        return m


def main():
    spin_node(GlobalPathNode)


if __name__ == '__main__':
    main()
