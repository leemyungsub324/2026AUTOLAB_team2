"""local_planner 의 경로(LocalPath)를 받아 구동 명령을 내는 노드. 알고리즘은 core/tracking.py 에 있다.

gap_follow_node.py, wall_follow_node.py 가 노드 이름과 토픽만 바꿔 이 클래스를 띄운다.
"""
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.time import Time

from control.core.tracking import PID, TrackParams, track
from control.ros_utils import make_drive
from msgs.msg import LocalPath
from perception.ros_utils import load_params, spin_node


class PathFollowNode(Node):

    def __init__(self, name, path_topic, drive_topic):
        super().__init__(name, automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, TrackParams)
        self.pid = PID(self.p.kp, self.p.ki, self.p.kd, self.p.i_limit)
        self.last_stamp = None
        self.pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.create_subscription(LocalPath, path_topic, self.on_path, 10)

    def on_path(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9  # 경로를 만든 스캔의 시각
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp

        steer, speed = track(msg.valid, msg.x, msg.y, msg.clearance, self.pid, dt, self.p)
        self.pub.publish(make_drive(self.get_clock().now().to_msg(), steer, speed))


def run(name, path_topic, drive_topic):
    spin_node(lambda: PathFollowNode(name, path_topic, drive_topic))
