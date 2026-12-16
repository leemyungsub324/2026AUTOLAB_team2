"""/image_raw 의 바닥 밝기를 재서 카메라 드라이버의 exposure_time 파라미터를 천천히 바꾼다. 알고리즘은 core/exposure.py.

/drive, /autonomy 같은 명령 토픽은 내보내지 않는다. 카메라 노드의 파라미터만 바꾼다.
"""
from cv_bridge import CvBridge
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from perception.core.exposure import ExposureParams, next_exposure, scene_brightness
from perception.ros_utils import load_params, spin_node

IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)  # lane_detector 와 같다
PARAM = 'exposure_time'


class ExposureNode(Node):

    def __init__(self):
        super().__init__('exposure_control', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, ExposureParams)
        camera = self.get_parameter('camera_node').value
        self.period_s = self.get_parameter('update_period_s').value
        self.bridge = CvBridge()
        self.image = None
        self.exposure_us = None  # 카메라에서 읽어 온 현재 값. None 이면 다시 읽는다
        self.busy = False        # 서비스 호출이 끝나기 전에는 다음 호출을 하지 않는다
        self.get_cli = self.create_client(GetParameters, f'/{camera}/get_parameters')
        self.set_cli = self.create_client(SetParameters, f'/{camera}/set_parameters')
        self.create_subscription(Image, '/image_raw', self.on_image, IMAGE_QOS)
        self.create_timer(self.period_s, self.on_timer)

    def on_image(self, msg):
        self.image = msg

    def on_timer(self):
        if self.busy or self.image is None:
            return
        if self.exposure_us is None:
            self.read_exposure()
            return
        img = self.bridge.imgmsg_to_cv2(self.image, 'bgr8')
        brightness = scene_brightness(img, self.p)
        new = next_exposure(brightness, self.exposure_us, self.p)
        if new != self.exposure_us:
            self.get_logger().info(f'밝기 {brightness:.0f} → 노출 {self.exposure_us:.0f} → {new:.0f} us')
            self.write_exposure(new)

    def read_exposure(self):
        if not self.get_cli.service_is_ready():
            self.get_logger().warn('카메라 노드의 get_parameters 서비스가 아직 없다', throttle_duration_sec=5.0)
            return
        self.busy = True
        request = GetParameters.Request(names=[PARAM])
        self.get_cli.call_async(request).add_done_callback(self.on_read)

    def on_read(self, future):
        self.busy = False
        values = future.result().values if future.result() else []
        if values and values[0].double_value > 0.0:
            self.exposure_us = values[0].double_value

    def write_exposure(self, exposure_us):
        if not self.set_cli.service_is_ready():
            self.exposure_us = None
            return
        self.busy = True
        request = SetParameters.Request(parameters=[Parameter(PARAM, value=exposure_us).to_parameter_msg()])
        self.set_cli.call_async(request).add_done_callback(lambda f: self.on_write(f, exposure_us))

    def on_write(self, future, exposure_us):
        self.busy = False
        results = future.result().results if future.result() else []
        if results and results[0].successful:
            self.exposure_us = exposure_us
        else:
            reason = results[0].reason if results else '응답 없음'
            self.get_logger().warn(f'노출을 바꾸지 못했다: {reason}')
            self.exposure_us = None  # 카메라가 실제로 가진 값을 다시 읽는다


def main():
    spin_node(ExposureNode)


if __name__ == '__main__':
    main()
