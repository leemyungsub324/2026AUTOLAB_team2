"""/lane_state, /lane_waypoints_model → /drive_lane. 경로 선택과 조향은 core/lane_ctrl.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
from rclpy.node import Node

from control.core.lane_ctrl import (LaneCtrlParams, TurnHoldParams, TurnHoldState, pure_pursuit,
                                    select_path, turn_hold)
from control.ros_utils import make_drive
from msgs.msg import LaneState
from perception.ros_utils import load_params, spin_node


class LaneFollowNode(Node):

    def __init__(self):
        super().__init__('lane_follow', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LaneCtrlParams)
        self.hp = load_params(self, TurnHoldParams)
        self.hold = TurnHoldState()
        self.model = None           # (xs, ys, 받은 시각)
        self.last_steer = 0.0
        self.last_valid_t = -np.inf
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive_lane', 10)
        self.create_subscription(LaneState, '/lane_state', self.on_lane, 10)
        self.create_subscription(LaneState, '/lane_waypoints_model', self.on_model, 10)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_model(self, msg):
        self.model = (np.array(msg.x), np.array(msg.y), self.now_s()) if msg.valid else None

    def on_lane(self, msg):
        now_s = self.now_s()
        classic = (np.array(msg.x), np.array(msg.y)) if msg.valid else None
        fresh = self.model is not None and now_s - self.model[2] <= self.p.model_timeout_s
        path = select_path(classic, self.model[:2] if fresh else None, self.p)
        if path is not None:
            xs, ys, source = path
            self.last_valid_t = now_s
            steer = pure_pursuit(
                xs, ys, self.p.lookahead_m, self.p.wheelbase, np.radians(self.p.max_steer_deg))
            self.last_steer, self.hold = turn_hold(steer, now_s, self.hold, self.hp)
            speed = self.p.speed
            self.get_logger().debug(f'경로: {source}')
        elif now_s - self.last_valid_t <= self.p.lost_hold_s:
            # 차선을 잠깐 잃으면 마지막 조향으로 천천히 간다. 바로 서면 화면이 그대로라 복구되지 않고,
            # 테이프 끝과 파이프 시작 사이의 틈도 넘지 못한다. 그동안에도 AEB는 동작한다.
            speed = self.p.lost_speed
        else:
            return  # 명령을 내지 않으면 mode_manager가 명령이 끊긴 것을 보고 차를 세운다.
        self.pub.publish(make_drive(self.get_clock().now().to_msg(), self.last_steer, speed))


def main():
    spin_node(LaneFollowNode)


if __name__ == '__main__':
    main()
