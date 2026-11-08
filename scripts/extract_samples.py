#!/usr/bin/env python3
"""rosbag에서 pytest용 샘플을 뽑아 data/samples/<bag 이름>/ 에 저장한다.

    source install/setup.bash
    python3 scripts/extract_samples.py bags/lap1 --every 20 --max 30

스캔은 scan_0000.npy 로 저장한다. (N, 2) 배열이고 각 행은 [거리, 각도]다.
    ranges, angles = np.load('scan_0000.npy').T
이미지는 image_0000.png 로 저장한다. 컬러는 BGR, 모노는 흑백이다.
"""
import argparse
import pathlib

from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

ROOT = pathlib.Path(__file__).resolve().parent.parent


def open_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'))
    return reader


def save_scan(msg, path):
    ranges = np.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
    np.save(path, np.column_stack([ranges, angles]))


def save_image(msg, path, bridge):
    encoding = 'mono8' if msg.encoding.startswith('mono') else 'bgr8'
    cv2.imwrite(str(path), bridge.imgmsg_to_cv2(msg, encoding))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', type=pathlib.Path, help='rosbag 폴더')
    parser.add_argument('--scan-topic', default='/scan_filtered')
    parser.add_argument('--image-topic', default='/flir_camera/image_raw')
    parser.add_argument('--every', type=int, default=20, help='N개 메시지마다 하나씩 저장')
    parser.add_argument('--max', type=int, default=30, help='토픽별 최대 저장 개수')
    parser.add_argument('--out', type=pathlib.Path, default=ROOT / 'data' / 'samples')
    args = parser.parse_args()

    reader = open_bag(args.bag)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    bridge = CvBridge()
    # 토픽 이름 → (파일 접두사, 확장자, 저장 함수)
    wanted = {
        args.scan_topic: ('scan', 'npy', save_scan),
        args.image_topic: ('image', 'png', lambda m, p: save_image(m, p, bridge)),
    }
    missing = [topic for topic in wanted if topic not in types]
    if len(missing) == len(wanted):
        raise SystemExit(f'bag에 찾는 토픽이 없습니다. 있는 토픽: {sorted(types)}')
    for topic in missing:
        print(f'건너뜀 (bag에 없음): {topic}')

    out_dir = args.out / args.bag.resolve().name
    out_dir.mkdir(parents=True, exist_ok=True)
    seen = dict.fromkeys(wanted, 0)
    saved = dict.fromkeys(wanted, 0)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in wanted or saved[topic] >= args.max:
            continue
        seen[topic] += 1
        if (seen[topic] - 1) % args.every != 0:
            continue
        prefix, extension, save = wanted[topic]
        path = out_dir / f'{prefix}_{saved[topic]:04d}.{extension}'
        save(deserialize_message(data, get_message(types[topic])), path)
        saved[topic] += 1

    size_mb = sum(f.stat().st_size for f in out_dir.iterdir()) / 1e6
    print(f'{out_dir}: ' + ', '.join(f'{wanted[t][0]} {n}개' for t, n in saved.items())
          + f', 합계 {size_mb:.1f} MB')


if __name__ == '__main__':
    main()
