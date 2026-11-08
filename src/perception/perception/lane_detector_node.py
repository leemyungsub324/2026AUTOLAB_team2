"""/image_raw → /lane_state. 차선 검출 로직은 core/lane.py 에 있다."""
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from msgs.msg import LaneState
from perception.core.lane import LaneParams, lane_error, lane_mask
from perception.ros_utils import load_params, spin_node

# 이미지는 RELIABLE로 받는다. 큰 메시지를 best-effort로 받으면 프레임이 뭉텅이로 빠진다.
# (실측, 0.77 MB 30 Hz: best-effort 최대 간격 0.30초, RELIABLE 0.045초)
# 카메라 드라이버는 RELIABLE로 발행한다. depth=1 이라 처리가 밀려도 최신 프레임만 본다.
IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


class LaneDetectorNode(Node):

    def __init__(self):
        super().__init__('lane_detector', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LaneParams)
        self.bridge = CvBridge()
        self.pub = self.create_publisher(LaneState, '/lane_state', 10)
        self.create_subscription(Image, '/image_raw', self.on_image, IMAGE_QOS)

    def on_image(self, msg):
        # 컬러/모노가 아직 미확인이라 메시지의 인코딩을 보고 고른다. Bayer는 bgr8로 변환된다.
        encoding = 'mono8' if msg.encoding.startswith('mono') else 'bgr8'
        img = self.bridge.imgmsg_to_cv2(msg, encoding)
        lateral, heading, valid, num_lines = lane_error(lane_mask(img, self.p), self.p)

        out = LaneState()
        out.header = msg.header
        out.valid = bool(valid)
        out.lateral_error = float(lateral)
        out.heading_error = float(heading)
        out.num_lines = int(num_lines)
        self.pub.publish(out)


def main():
    spin_node(LaneDetectorNode)


if __name__ == '__main__':
    main()
