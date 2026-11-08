"""/lane_state → /drive_lane. 조향 계산은 core/lane_ctrl.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
from rclpy.node import Node

from control.core.lane_ctrl import LaneCtrlParams, lane_steer
from control.ros_utils import make_drive
from msgs.msg import LaneState
from perception.ros_utils import load_params, spin_node


class LaneFollowNode(Node):

    def __init__(self):
        super().__init__('lane_follow', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LaneCtrlParams)
        self.last_steer = 0.0
        self.last_valid_t = -np.inf
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive_lane', 10)
        self.create_subscription(LaneState, '/lane_state', self.on_lane, 10)

    def on_lane(self, msg):
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        if msg.valid:
            self.last_valid_t = now_s
            self.last_steer = lane_steer(msg.lateral_error, msg.heading_error, self.p)
            speed = self.p.speed
        elif now_s - self.last_valid_t <= self.p.lost_hold_s:
            # 차선을 잠깐 잃으면 마지막 조향으로 천천히 간다. 바로 서면 화면이 그대로라 복구되지 않고,
            # 테이프 끝과 파이프 시작 사이의 틈도 넘지 못한다. 그동안에도 AEB는 동작한다.
            speed = self.p.lost_speed
        else:
            return  # 명령을 내지 않으면 mode_manager가 명령이 끊긴 것을 보고 차를 세운다.
        self.pub.publish(make_drive(now.to_msg(), self.last_steer, speed))


def main():
    spin_node(LaneFollowNode)


if __name__ == '__main__':
    main()
