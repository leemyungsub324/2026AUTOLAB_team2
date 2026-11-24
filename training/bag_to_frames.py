#!/usr/bin/env python3
"""rosbag 의 카메라 영상을 프레임별 png 로 꺼낸다. 라벨링 전 단계에서 쓴다.

    python3 training/bag_to_frames.py <bag 폴더>                    0.5초에 한 장, 원본만
    python3 training/bag_to_frames.py <bag 폴더> --every 0          모든 프레임
    python3 training/bag_to_frames.py <bag 폴더> --bev              BEV 도 같이 (safe.yaml 의 카메라 값)
    python3 training/bag_to_frames.py <bag 폴더> --bev --pitch 7.5  pitch 만 바꿔서 BEV 확인

결과 (기본: frames/<bag 이름>/)
    raw/000123.png   Bayer → BGR 로 바꾼 원본 영상. 파일 번호 = bag 안의 프레임 번호
    bev/000123.png   --bev 일 때. lane_detector 노드와 같은 함수로 만든 BEV
    frames.csv       frame, t_s(녹화 시작부터 초), stamp_ns

ROS Humble 이 깔린 PC 에서 돈다 (rosbag2_py). 먼저 source /opt/ros/humble/setup.bash.
ROS 패키지가 아니라서 빌드할 필요는 없다.
"""
import argparse
import csv
import pathlib
import sys

import cv2
import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'src' / 'perception'))
from perception.calib_io import load_ost  # noqa: E402
from perception.core.camera import bev_maps, scale_intrinsics  # noqa: E402

TOPIC = '/flir_camera/image_raw'
# cv_bridge 와 같은 변환. bayer_rggb8 에 BayerRG 를 쓰면 노란 테이프가 하늘색이 된다 (IRCV 3주차 34쪽)
BAYER = {'bayer_rggb8': cv2.COLOR_BayerBG2BGR, 'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
         'bayer_gbrg8': cv2.COLOR_BayerGR2BGR, 'bayer_grbg8': cv2.COLOR_BayerGB2BGR}


def to_bgr(msg):
    rows = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in BAYER:
        return cv2.cvtColor(rows[:, :msg.width], BAYER[msg.encoding])
    if msg.encoding == 'mono8':
        return cv2.cvtColor(rows[:, :msg.width], cv2.COLOR_GRAY2BGR)
    color = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        return color.copy()
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    raise ValueError(f'모르는 영상 형식: {msg.encoding}')


def make_bev_maps(size, args):
    with open(args.config) as f:
        p = yaml.safe_load(f)['lane_detector']['ros__parameters']
    K, D, calib_size = load_ost(REPO / 'src' / 'bringup' / 'config' / 'ost.yaml')
    pitch = p['cam_pitch_deg'] if args.pitch is None else args.pitch
    height = p['cam_height_m'] if args.height is None else args.height
    print(f'BEV: pitch {pitch}°, 높이 {height} m, cam_x {p["cam_x_m"]} m')
    return bev_maps(scale_intrinsics(K, calib_size, size), D, size, pitch, height, p['cam_x_m'],
                    p['bev_x_range_m'], p['bev_y_range_m'], p['bev_res_m'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='bag 폴더 (metadata.yaml 이 있는 곳)')
    ap.add_argument('--out', help='저장 폴더. 기본 frames/<bag 이름>')
    ap.add_argument('--every', type=float, default=0.5, help='몇 초에 한 장 (0 이면 전부). 기본 0.5')
    ap.add_argument('--start', type=float, default=0.0, help='녹화 시작부터 몇 초부터')
    ap.add_argument('--end', type=float, default=float('inf'), help='녹화 시작부터 몇 초까지')
    ap.add_argument('--bev', action='store_true', help='BEV 도 저장')
    ap.add_argument('--config', default=str(REPO / 'src' / 'bringup' / 'config' / 'safe.yaml'))
    ap.add_argument('--pitch', type=float, help='cam_pitch_deg 대신 쓸 값 (아래가 +)')
    ap.add_argument('--height', type=float, help='cam_height_m 대신 쓸 값')
    args = ap.parse_args()

    bag = pathlib.Path(args.bag).expanduser().resolve()
    if not (bag / 'metadata.yaml').exists():
        sys.exit(f'{bag}/metadata.yaml 이 없습니다. 먼저: ros2 bag reindex {bag} -s sqlite3')
    out = pathlib.Path(args.out) if args.out else REPO / 'frames' / bag.name
    (out / 'raw').mkdir(parents=True, exist_ok=True)
    if args.bev:
        (out / 'bev').mkdir(exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))

    maps, t0, next_t, n, saved = None, None, args.start, 0, 0
    with open(out / 'frames.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['frame', 't_s', 'stamp_ns'])
        while reader.has_next():
            _, data, stamp = reader.read_next()
            t0 = stamp if t0 is None else t0
            t = (stamp - t0) / 1e9
            frame, n = n, n + 1
            # 0.1초 간격이면 0.0, 0.1, 0.2 … 눈금마다 그 뒤 첫 프레임을 고른다. 프레임이 빠진 구간은 건너뛴다
            if t < next_t or t > args.end:
                continue
            if args.every > 0:
                next_t += args.every * (np.floor((t - next_t) / args.every) + 1)
            img = to_bgr(deserialize_message(data, Image))
            name = f'{frame:06d}.png'
            cv2.imwrite(str(out / 'raw' / name), img)
            if args.bev:
                if maps is None:
                    maps = make_bev_maps((img.shape[1], img.shape[0]), args)
                cv2.imwrite(str(out / 'bev' / name), cv2.remap(img, *maps, cv2.INTER_LINEAR))
            w.writerow([frame, f'{t:.3f}', stamp])
            saved += 1
    if n == 0:
        sys.exit(f'{TOPIC} 메시지가 없습니다. ros2 bag info {bag} 로 토픽을 확인하세요.')
    print(f'{n} 프레임 중 {saved} 장 저장: {out}')


if __name__ == '__main__':
    main()
