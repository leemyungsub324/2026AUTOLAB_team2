"""bag 의 카메라 프레임을 시뮬레이터가 읽는 cam_<이름>.json 으로 뽑는다. ROS 없이 돈다.

    PYTHONNOUSERSITE=1 python3 tools/cam_sim/extract_frames.py <bag 폴더> <몇 장마다 하나> <이름> [출력 폴더]

예: python3 tools/cam_sim/extract_frames.py ~/bags/1210_1724 4 1724 tools/cam_sim
출력 폴더 기본값은 이 파일이 있는 폴더다. index.html 의 bag 선택 이름(1721, 1724)과 같은 이름으로 만들어야 한다.
bag 은 /flir_camera/image_raw 와 /mode 가 들어 있어야 한다 (camera 또는 all 프리셋).
"""
import base64
import json
import pathlib
import sys

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

JPEG_QUALITY = 92


def main():
    bag, step, label = pathlib.Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
    out_dir = pathlib.Path(sys.argv[4]) if len(sys.argv) > 4 else pathlib.Path(__file__).parent
    out = []
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        modes = [(s, r.deserialize(raw, c.msgtype).data)
                 for c, s, raw in r.messages(connections=[c for c in r.connections if c.topic == '/mode'])]
        images = [c for c in r.connections if c.topic == '/flir_camera/image_raw']
        start = None
        for i, (con, stamp, raw) in enumerate(r.messages(connections=images)):
            start = stamp if start is None else start
            if i % step:
                continue
            m = r.deserialize(raw, con.msgtype)
            img = cv2.cvtColor(np.asarray(m.data, np.uint8).reshape(m.height, m.width), cv2.COLOR_BayerBG2BGR)
            mode = [d for s, d in modes if s <= stamp]
            jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY,
                                             cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444])[1]
            out.append(json.dumps({'t': round((stamp - start) / 1e9, 2), 'mode': mode[-1] if mode else '-',
                                   'img': base64.b64encode(jpg).decode()}))
    path = out_dir / f'cam_{label}.json'
    path.write_text('[\n' + ',\n'.join(out) + '\n]\n')
    print(path, len(out), '장')


if __name__ == '__main__':
    main()
