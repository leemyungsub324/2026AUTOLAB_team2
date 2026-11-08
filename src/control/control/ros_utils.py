"""제어기 노드가 같이 쓰는 ROS 보조 함수."""
from ackermann_msgs.msg import AckermannDriveStamped


def make_drive(stamp, steer, speed):
    """조향각(rad)과 속도(m/s)로 구동 메시지를 만든다."""
    msg = AckermannDriveStamped()
    msg.header.stamp = stamp
    msg.drive.steering_angle = float(steer)
    msg.drive.speed = float(speed)
    return msg
