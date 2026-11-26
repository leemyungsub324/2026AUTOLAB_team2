"""/image_raw → /lane_bev, /lane_state, /tape_points.

기하는 core/camera.py, 차선 검출은 core/lane.py, 테이프 벽 점은 core/tape.py 에 있다.
"""
import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2

from msgs.msg import LaneState
from perception.calib_io import load_ost
from perception.core.camera import bev_maps, scale_intrinsics
from perception.core.lane import LaneParams, lane_mask, lane_waypoints
from perception.core.tape import TapeParams, tape_points
from perception.ros_utils import load_params, points_to_cloud, spin_node

LOG_THROTTLE_S = 2.0

# 이미지는 RELIABLE로 받는다. 큰 메시지를 best-effort로 받으면 프레임이 뭉텅이로 빠진다.
# (실측, 0.77 MB 30 Hz: best-effort 최대 간격 0.30초, RELIABLE 0.045초)
# 카메라 드라이버는 RELIABLE로 발행한다. depth=1 이라 처리가 밀려도 최신 프레임만 본다.
IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


class LaneDetectorNode(Node):

    def __init__(self):
        super().__init__('lane_detector', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, LaneParams)
        self.tape = load_params(self, TapeParams)
        self.calib = load_ost(self.p.calib_file)
        self.maps = None  # 첫 영상의 해상도를 보고 만든다
        self.bridge = CvBridge()
        self.pub = self.create_publisher(LaneState, '/lane_state', 10)
        self.bev_pub = self.create_publisher(Image, '/lane_bev', IMAGE_QOS)
        self.tape_pub = self.create_publisher(PointCloud2, '/tape_points', 10)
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

        # 테이프 점은 매 프레임 낸다(비어 있어도). local_grid 가 카메라가 살아 있는지 이걸로 안다.
        p = self.p
        points, ids = tape_points(bev, p.bev_x_range_m, p.bev_y_range_m, p.bev_res_m, self.tape)
        self.tape_pub.publish(points_to_cloud(points, ids, msg.header.stamp, 'base_link'))

        try:
            xs, ys, valid, num_lines = lane_waypoints(lane_mask(bev, self.p), self.p)
        except NotImplementedError as error:  # 차선 함수가 아직 stub이어도 테이프 점은 계속 낸다
            self.get_logger().warning(str(error), throttle_duration_sec=LOG_THROTTLE_S)
            return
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
