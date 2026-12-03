"""차선 인지 확인 화면. 카메라 원본 + BEV + 테이프 마스크 + 고전/모델 waypoint 를 웹 페이지로 보여 준다.

VS Code 에서 Ctrl+Shift+P → "Simple Browser: Show" → http://localhost:8080 으로 본다.
자세한 사용법은 같은 폴더의 README.md.

두 가지 입력
- 실차 (기본): ROS 토픽을 구독한다. Jetson 에서 race.launch.py 를 띄운 상태로 실행한다.
    export ROS_DOMAIN_ID=2 && source install/setup.bash
    python3 tools/lane_viewer/lane_viewer.py
- bag: 녹화한 rosbag 을 차량과 같은 순서(BEV → 고전 검출 → 모델 → 경로 선택)로 다시 돌린다. ROS 없이 된다.
    python3 tools/lane_viewer/lane_viewer.py --bag bags/1201_2023 --model models/current

주행에 쓰지 않는 확인 도구라서 ROS 패키지가 아니다. 그리기는 perception/core/viz.py 에 있다.
"""
import argparse
from dataclasses import fields
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
# 설치된 패키지(source install/setup.bash)나 PYTHONPATH 가 먼저다. 없으면 레포의 src 를 쓴다.
sys.path.extend([str(ROOT / 'src' / 'perception'), str(ROOT / 'src' / 'control')])

from perception.core.camera import bev_maps, scale_intrinsics  # noqa: E402
from perception.core.lane import LaneParams, lane_mask, lane_waypoints  # noqa: E402
from perception.core.viz import draw_lane_view  # noqa: E402
from control.core.lane_ctrl import LaneCtrlParams, pure_pursuit, select_path  # noqa: E402

PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>lane viewer</title>
<style>body{margin:0;background:#111;color:#ccc;font-family:sans-serif}img{max-width:100%}
p{margin:6px 10px;font-size:13px}</style></head><body>
<p>왼쪽: 카메라 원본 | 가운데: BEV (자홍=노란 테이프 검출, 초록=고전 waypoint, 하늘=모델 waypoint, 회색=차 중심) | 오른쪽: 상태</p>
<img id="v" alt="화면을 기다리는 중... (서버가 꺼졌으면 lane_viewer.py 를 다시 실행)">
<script>
// 한 장씩 계속 다시 받는다. VS Code Simple Browser 같은 웹뷰에서도 보이게 MJPEG 스트림 대신 쓴다.
const v = document.getElementById('v');
function next() { v.src = '/frame.jpg?t=' + Date.now(); }
v.onload = () => setTimeout(next, 50);
v.onerror = () => setTimeout(next, 1000);
next();
</script></body></html>""".encode('utf-8')


def load_section(config, section, cls):
    """safe.yaml 한 섹션의 ros__parameters 에서 dataclass 필드만 골라 만든다."""
    values = config[section]['ros__parameters']
    return cls(**{f.name: values[f.name] for f in fields(cls) if f.name in values})


class Frame:
    """가장 최근 화면 한 장(JPEG). 웹 서버 스레드와 그리는 쪽이 같이 쓴다."""

    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = None

    def put(self, image):
        ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.lock:
                self.jpeg = data.tobytes()

    def get(self):
        with self.lock:
            return self.jpeg


def serve(frame, port, fps):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path.startswith('/frame.jpg'):
                data = frame.get()
                if data is None:
                    self.send_error(503, 'no frame yet')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if self.path != '/stream':
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.end_headers()
                self.wfile.write(PAGE)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            try:
                while True:
                    data = frame.get()
                    if data is not None:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + data + b'\r\n')
                    time.sleep(1.0 / fps)
            except (BrokenPipeError, ConnectionResetError):
                pass  # 브라우저 탭을 닫았다

    server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'확인 화면: http://localhost:{port}  (VS Code: Ctrl+Shift+P → Simple Browser: Show)', flush=True)


def status_lines(classic, model, num_lines, mode, ctrl, ages):
    """오른쪽 글자. 문제가 있는 줄은 빨간색(경고)으로 표시한다."""
    lines = []
    for name, age in ages:
        if age is None:
            lines.append((f'{name}: NO DATA', True))
        else:
            lines.append((f'{name}: {age:.1f}s ago', age > 1.0))
    lines.append((f'mode: {mode or "?"}', mode not in (None, 'LANE')))
    lines.append((f'classic: {"OK" if classic else "NONE"}  lines={num_lines}', classic is None))
    lines.append((f'model: {"OK" if model else "NONE"}', model is None))
    if classic is not None and model is not None and len(classic[0]) == len(model[0]):
        dev = float(np.max(np.hypot(classic[0] - model[0], classic[1] - model[1])))
        lines.append((f'classic-model dev: {dev:.2f} m (limit {ctrl.max_model_dev_m})', dev > ctrl.max_model_dev_m))
    path = select_path(classic, model, ctrl)
    if path is None:
        lines.append(('path: NONE -> lane lost', True))
    else:
        xs, ys, source = path
        lines.append((f'path used: {source}', False))
        try:
            steer = np.degrees(pure_pursuit(xs, ys, ctrl.lookahead_m, ctrl.wheelbase, np.radians(ctrl.max_steer_deg)))
            lines.append((f'steer: {steer:+.1f} deg (left +)', False))
        except NotImplementedError:
            lines.append(('steer: pure_pursuit not implemented', True))
    for xs_ys, name in ((classic, 'classic'), (model, 'model')):
        if xs_ys is not None:
            i = int(np.argmin(np.abs(np.asarray(xs_ys[0]) - 1.5)))
            lines.append((f'{name} y@1.5m: {xs_ys[1][i]:+.2f} m', False))
    return lines


def classic_waypoints(mask, params):
    try:
        xs, ys, valid, num_lines = lane_waypoints(mask, params)
    except NotImplementedError:
        return None, 'n/a'
    return ((np.asarray(xs), np.asarray(ys)) if valid else None), num_lines


def run_bag(a, frame, grid):
    """bag 을 차량과 같은 순서로 다시 돌린다. 모델은 onnxruntime CPU."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    bag = Path(a.bag)
    config = yaml.safe_load(((bag / 'config' / 'safe.yaml') if (bag / 'config' / 'safe.yaml').exists()
                             else Path(a.config)).read_text(encoding='utf-8'))
    lp = load_section(config, 'lane_detector', LaneParams)
    ctrl = load_section(config, 'lane_follow', LaneCtrlParams)
    ost = yaml.safe_load(((bag / 'config' / 'ost.yaml') if (bag / 'config' / 'ost.yaml').exists()
                          else ROOT / 'src' / 'bringup' / 'config' / 'ost.yaml').read_text(encoding='utf-8'))
    K0 = np.array(ost['camera_matrix']['data']).reshape(3, 3)
    D = np.array(ost['distortion_coefficients']['data'])
    session = meta = None
    if a.model:
        import onnxruntime
        from perception.core.model_io import bev_to_input, output_to_waypoints
        session = onnxruntime.InferenceSession(str(Path(a.model) / 'model.onnx'), providers=['CPUExecutionProvider'])
        meta = json.loads((Path(a.model) / 'meta.json').read_text(encoding='utf-8'))
        max_ratio = config['lane_model']['ros__parameters']['max_dist_ratio']
    codes = {'bayer_rggb8': cv2.COLOR_BayerBG2BGR, 'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
             'bayer_gbrg8': cv2.COLOR_BayerGR2BGR, 'bayer_grbg8': cv2.COLOR_BayerGB2BGR,
             'rgb8': cv2.COLOR_RGB2BGR, 'mono8': cv2.COLOR_GRAY2BGR}
    while True:
        with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
            topics = {'/flir_camera/image_raw', '/mode'}
            cons = [c for c in reader.connections if c.topic in topics]
            maps, start_bag, start_wall, next_t, mode = None, None, time.time(), 0.0, None
            for con, stamp, raw in reader.messages(connections=cons):
                msg = reader.deserialize(raw, con.msgtype)
                if con.topic == '/mode':
                    mode = msg.data
                    continue
                start_bag = stamp if start_bag is None else start_bag
                t = (stamp - start_bag) / 1e9
                if t < next_t:
                    continue
                next_t = t + 1.0 / a.fps
                time.sleep(max(0.0, start_wall + t / a.speed - time.time()))
                data = np.asarray(msg.data, np.uint8).reshape(msg.height, msg.step)
                if msg.encoding == 'bgr8':
                    img = data[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
                else:
                    img = cv2.cvtColor(np.ascontiguousarray(data[:, :msg.width * (3 if msg.encoding == 'rgb8' else 1)]
                                                            .reshape(msg.height, msg.width, -1)), codes[msg.encoding])
                if maps is None:
                    K = scale_intrinsics(K0, (ost['image_width'], ost['image_height']), (msg.width, msg.height))
                    maps = bev_maps(K, D, (msg.width, msg.height), lp.cam_pitch_deg, lp.cam_height_m, lp.cam_x_m,
                                    lp.bev_x_range_m, lp.bev_y_range_m, lp.bev_res_m)
                bev = cv2.remap(img, *maps, cv2.INTER_LINEAR)
                mask = lane_mask(bev, lp)
                classic, num_lines = classic_waypoints(mask, lp)
                model = None
                if session is not None:
                    out = session.run(None, {session.get_inputs()[0].name: bev_to_input(bev)})[0]
                    mx, my, ok = output_to_waypoints(out, meta['waypoint_dists_m'], meta['norm_m'], max_ratio)
                    model = (mx, my) if ok else None
                lines = [(f'{bag.name}  t={t:5.1f}s', False)]
                lines += status_lines(classic, model, num_lines, mode, ctrl,
                                      [('camera', 0.0), ('model', 0.0 if session else None)])
                lines.append((f'yellow px: {int((mask > 0).sum())} (min {lp.min_pixels})',
                              int((mask > 0).sum()) < lp.min_pixels))
                frame.put(draw_lane_view(img, bev, mask, classic, model, lines, grid))
        if not a.loop:
            print('bag 끝', flush=True)
            return


def run_live(a, frame, grid):
    """실차: 토픽을 구독해서 a.fps 로 화면을 새로 그린다."""
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from msgs.msg import LaneState
    config = yaml.safe_load(Path(a.config).read_text(encoding='utf-8'))
    lp = load_section(config, 'lane_detector', LaneParams)
    ctrl = load_section(config, 'lane_follow', LaneCtrlParams)
    image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

    class Viewer(Node):
        def __init__(self):
            super().__init__('lane_viewer')
            self.bridge = CvBridge()
            self.raw = self.bev = self.classic = self.model = self.mode = None
            self.num_lines = 0
            self.seen = {}
            self.create_subscription(Image, a.image_topic, self.on_raw, image_qos)
            self.create_subscription(Image, '/lane_bev', self.on_bev, image_qos)
            self.create_subscription(LaneState, '/lane_state', self.on_classic, 10)
            self.create_subscription(LaneState, '/lane_waypoints_model', self.on_model, 10)
            self.create_subscription(String, '/mode', self.on_mode, 10)
            self.create_timer(1.0 / a.fps, self.render)

        def mark(self, name):
            self.seen[name] = time.time()

        def on_raw(self, msg):
            self.raw = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.mark('camera')

        def on_bev(self, msg):
            self.bev = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.mark('/lane_bev')

        def on_classic(self, msg):
            self.classic = (np.array(msg.x), np.array(msg.y)) if msg.valid else None
            self.num_lines = msg.num_lines
            self.mark('/lane_state')

        def on_model(self, msg):
            self.model = (np.array(msg.x), np.array(msg.y)) if msg.valid else None
            self.mark('/lane_waypoints_model')

        def on_mode(self, msg):
            self.mode = msg.data

        def render(self):
            now = time.time()
            ages = [(k, (now - self.seen[k]) if k in self.seen else None)
                    for k in ('camera', '/lane_bev', '/lane_state', '/lane_waypoints_model')]
            # 오래된 출력은 지운다. 화면에 남은 옛 점을 지금 것으로 착각하지 않게.
            classic = self.classic if dict(ages)['/lane_state'] is not None and dict(ages)['/lane_state'] < 1.0 else None
            model = self.model if dict(ages)['/lane_waypoints_model'] is not None and dict(ages)['/lane_waypoints_model'] < 1.0 else None
            mask = lane_mask(self.bev, lp) if self.bev is not None else None
            lines = status_lines(classic, model, self.num_lines, self.mode, ctrl, ages)
            if mask is not None:
                lines.append((f'yellow px: {int((mask > 0).sum())} (min {lp.min_pixels})',
                              int((mask > 0).sum()) < lp.min_pixels))
            frame.put(draw_lane_view(self.raw, self.bev, mask, classic, model, lines, grid))

    rclpy.init()
    node = Viewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bag', help='rosbag 폴더. 없으면 실차(ROS 토픽) 모드')
    parser.add_argument('--model', help='bag 모드에서 쓸 model.onnx, meta.json 폴더 (예: models/current)')
    parser.add_argument('--config', default=str(ROOT / 'src' / 'bringup' / 'config' / 'safe.yaml'),
                        help='파라미터 파일. bag 모드는 bag 안의 config/safe.yaml 을 먼저 쓴다')
    parser.add_argument('--image-topic', default='/flir_camera/image_raw')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--fps', type=float, default=10.0, help='화면을 새로 그리는 횟수 (Hz)')
    parser.add_argument('--speed', type=float, default=1.0, help='bag 재생 배속')
    parser.add_argument('--loop', action='store_true', help='bag 을 반복 재생')
    a = parser.parse_args()
    config = yaml.safe_load(Path(a.config).read_text(encoding='utf-8'))
    lp = load_section(config, 'lane_detector', LaneParams)
    grid = (lp.bev_x_range_m, lp.bev_y_range_m, lp.bev_res_m)
    frame = Frame()
    serve(frame, a.port, a.fps)
    try:
        (run_bag if a.bag else run_live)(a, frame, grid)
        if a.bag:
            while True:      # bag 이 끝나도 마지막 화면을 계속 보여 준다
                time.sleep(1.0)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
