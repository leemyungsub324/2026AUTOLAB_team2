"""/joy → /teleop. RB 토글로 자율주행을 켜고 끈다. 로직은 core/joy_toggle.py 에 있다."""
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

from mode_manager.core.joy_toggle import JoyParams, JoyToggle
from perception.ros_utils import load_params, spin_node


class JoyToggleNode(Node):

    def __init__(self):
        super().__init__('joy_toggle', automatically_declare_parameters_from_overrides=True)
        p = load_params(self, JoyParams)
        self.core = JoyToggle(p)
        self.teleop_pub = self.create_publisher(AckermannDriveStamped, '/teleop', 10)
        self.auto_pub = self.create_publisher(Bool, '/autonomy', 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_timer(1.0 / p.publish_rate_hz, self.on_timer)
        self.was_alive = False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joy(self, msg):
        if self.core.on_joy(msg.axes, msg.buttons, self.now()):
            self.get_logger().info('자율주행 ON' if self.core.auto else '자율주행 OFF')

    def on_timer(self):
        now = self.now()
        was_auto = self.core.auto
        cmd = self.core.output(now)
        alive = self.core.joy_alive(now)
        if self.was_alive and not alive:
            self.get_logger().warning('/joy 끊김: 자율주행 OFF, 정지')
        elif was_auto and not self.core.auto:
            self.get_logger().info('자율주행 OFF')
        self.was_alive = alive
        self.auto_pub.publish(Bool(data=self.core.auto))
        if cmd is None:
            return  # 조용히 있어야 mux 가 /drive 를 통과시킨다
        drive = AckermannDriveStamped()
        drive.header.stamp = self.get_clock().now().to_msg()
        drive.drive.speed, drive.drive.steering_angle = cmd
        self.teleop_pub.publish(drive)


def main():
    spin_node(JoyToggleNode)


if __name__ == '__main__':
    main()
