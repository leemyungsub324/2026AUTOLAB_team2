"""/lane_bev → /lane_waypoints_model. 학습한 모델로 waypoint 를 예측한다.

추론은 onnxruntime 으로 한다 (IRCV 3주차 waypoint_node.py 와 같다). Jetson에서는 providers 의
TensorrtExecutionProvider 가 TensorRT FP16 엔진을 만들어 쓰고, 없으면 CUDA, CPU 순으로 내려간다.
이 노드가 죽어도 lane_follow 는 고전 경로(/lane_state)로 계속 달린다.
"""
import pathlib

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from msgs.msg import LaneState
from perception.calib_io import load_model_meta
from perception.core.model_io import WaypointModelParams, bev_to_input, output_to_waypoints
from perception.ros_utils import load_params, spin_node

IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


def make_session(model_dir, providers, trt_fp16):
    """쓸 수 있는 실행 장치 중 providers 의 앞쪽 것으로 onnxruntime 세션을 만든다."""
    import onnxruntime  # 모델을 쓰지 않는 PC에는 없어도 되므로 여기서 import 한다
    available = onnxruntime.get_available_providers()
    options = {'TensorrtExecutionProvider': {
        'trt_fp16_enable': trt_fp16,
        'trt_engine_cache_enable': True,  # 엔진을 한 번 만들면 다음부터는 바로 뜬다
        'trt_engine_cache_path': str(model_dir),
    }}
    chosen = [(name, options.get(name, {})) for name in providers if name in available]
    return onnxruntime.InferenceSession(str(model_dir / 'model.onnx'), providers=chosen)


class LaneModelNode(Node):

    def __init__(self):
        super().__init__('lane_model', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, WaypointModelParams)
        model_dir = pathlib.Path(self.p.model_dir).expanduser()
        self.meta = load_model_meta(model_dir)
        self.session = make_session(model_dir, self.p.providers, self.p.trt_fp16)
        self.input_name = self.session.get_inputs()[0].name
        self.bridge = CvBridge()
        self.pub = self.create_publisher(LaneState, '/lane_waypoints_model', 10)
        self.create_subscription(Image, '/lane_bev', self.on_bev, IMAGE_QOS)
        self.get_logger().info(f'모델 {model_dir}, 실행 장치 {self.session.get_providers()[0]}')

    def on_bev(self, msg):
        if [msg.width, msg.height] != list(self.meta['bev_size']):
            self.get_logger().error(
                f"BEV {msg.width}x{msg.height} 가 모델이 학습된 {self.meta['bev_size']} 와 다르다",
                throttle_duration_sec=5.0)
            return
        bev = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        output = self.session.run(None, {self.input_name: bev_to_input(bev)})[0]
        xs, ys, valid = output_to_waypoints(
            output, self.meta['waypoint_dists_m'], self.meta['norm_m'], self.p.max_dist_ratio)

        out = LaneState()
        out.header = msg.header
        out.valid = valid
        out.x = [float(x) for x in xs] if valid else []
        out.y = [float(y) for y in ys] if valid else []
        self.pub.publish(out)


def main():
    spin_node(LaneModelNode)


if __name__ == '__main__':
    main()
