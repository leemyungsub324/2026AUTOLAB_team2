"""/image_raw → /lane_bev, /lane_state. 기하는 core/camera.py, 차선 검출은 core/lane.py 에 있다."""
import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from msgs.msg import LaneState
from perception.calib_io import load_ost
from perception.core.camera import bev_maps, scale_intrinsics
from perception.core.lane import LaneParams, lane_mask, lane_waypoints
from perception.ros_utils import load_params, spin_node

# 이미지는 RELIABLE로 받는다. 큰 메시지를 best-effort로 받으면 프레임이 뭉텅이로 빠진다.
# (실측, 0.77 MB 30 Hz: best-effort 최대 간격 0.30초, RELIABLE 0.045초)
# 카메라 드라이버는 RELIABLE로 발행한다. depth=1 이라 처리가 밀려도 최신 프레임만 본다.
IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


class LaneDetectorNode(Node):

    def __init__(self):
        super().__init__('lane_detector', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LaneParams)
        self.calib = load_ost(self.p.calib_file)
        self.maps = None  # 첫 영상의 해상도를 보고 만든다
        self.bridge = CvBridge()
        self.prev = None  # 바로 앞 프레임의 waypoint (xs, ys). 한 선일 때 쪽을 정한다 (core/lane.py waypoints_from_lines)
        self.pub = self.create_publisher(LaneState, '/lane_state', 10)
        self.bev_pub = self.create_publisher(Image, '/lane_bev', IMAGE_QOS)
        self.create_subscription(Image, '/image_raw', self.on_image, IMAGE_QOS)

    def make_maps(self, size):
        """보정 해상도(1920×1200)의 K를 실제 영상 해상도(비닝 후 640×400)로 줄여 remap 표를 만든다."""
        K, D, calib_size = self.calib
        p = self.p
        return bev_maps(scale_intrinsics(K, calib_size, size), D, size,
                        p.cam_pitch_deg, p.cam_height_m, p.cam_x_m,
                        p.bev_x_range_m, p.bev_y_range_m, p.bev_res_m)

    def on_image(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')  # Bayer 는 여기서 BGR 로 바뀐다
        if self.maps is None:
            self.maps = self.make_maps((msg.width, msg.height))
        bev = cv2.remap(img, *self.maps, cv2.INTER_LINEAR)
        if self.bev_pub.get_subscription_count() > 0:  # 모델 노드나 rviz 가 볼 때만 보낸다
            self.bev_pub.publish(self.bridge.cv2_to_imgmsg(bev, 'bgr8', msg.header))

        xs, ys, valid, num_lines = lane_waypoints(lane_mask(bev, self.p), self.p, self.prev)
        self.prev = (xs, ys) if valid else None
        out = LaneState()
        out.header = msg.header
        out.valid = bool(valid)
        out.num_lines = int(num_lines)
        out.x = [float(x) for x in xs]
        out.y = [float(y) for y in ys]
        self.pub.publish(out)


def main():
    spin_node(LaneDetectorNode)


if __name__ == '__main__':
    main()
