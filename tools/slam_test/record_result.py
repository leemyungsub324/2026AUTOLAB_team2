"""slam_toolbox 가 도는 동안 /map 최신본과 map → base_link 궤적을 모아 npz 로 저장한다. SIGTERM·SIGINT 에 저장.

run_slam.sh 가 띄운다. use_sim_time 으로 bag 시각을 쓴다.
"""
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

PERIOD_S = 0.05


def yaw_of(q):
    return float(2 * np.arctan2(q.z, q.w))


class Recorder(Node):
    def __init__(self, out):
        super().__init__('slam_result_recorder')
        self.out = out
        self.map = None
        self.traj = []      # (t, map x, y, yaw, odom x, y, yaw)
        self.buf = Buffer()
        TransformListener(self.buf, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_timer(PERIOD_S, self.on_timer)

    def on_map(self, m):
        self.map = m

    def on_timer(self):
        try:
            a = self.buf.lookup_transform('map', 'base_link', Time())
            b = self.buf.lookup_transform('odom', 'base_link', Time())
        except Exception:
            return
        t = a.header.stamp.sec + a.header.stamp.nanosec * 1e-9
        if self.traj and t <= self.traj[-1][0]:
            return
        ta, tb = a.transform, b.transform
        self.traj.append((t, ta.translation.x, ta.translation.y, yaw_of(ta.rotation),
                          tb.translation.x, tb.translation.y, yaw_of(tb.rotation)))

    def save(self):
        kw = {'traj': np.array(self.traj)}
        if self.map is not None:
            info = self.map.info
            kw['grid'] = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
            kw['origin'] = np.array([info.origin.position.x, info.origin.position.y])
            kw['resolution'] = info.resolution
        np.savez_compressed(self.out, **kw)
        print(f'saved {self.out}: traj {len(self.traj)}, map {"yes" if self.map is not None else "no"}', flush=True)


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    try:
        rclpy.spin(node)
    except BaseException:     # rclpy 가 신호를 받으면 context 를 닫아 spin 이 예외로 끝난다
        pass
    node.save()


if __name__ == '__main__':
    main()
