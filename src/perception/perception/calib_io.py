"""보정 파일과 모델 정보를 읽는다. 파일 입출력이라 core/ 에 두지 않는다. rclpy는 쓰지 않는다."""
import json
import pathlib

import numpy as np
import yaml


def load_ost(path):
    """ROS camera_calibration 결과(ost.yaml)를 읽는다.

    Returns:
        (K, D, size): 3×3 카메라 행렬, 왜곡 계수, 보정할 때의 (가로, 세로) 해상도
    """
    with open(path) as f:
        calib = yaml.safe_load(f)
    K = np.array(calib['camera_matrix']['data'], dtype=float).reshape(3, 3)
    D = np.array(calib['distortion_coefficients']['data'], dtype=float)
    return K, D, (int(calib['image_width']), int(calib['image_height']))


def load_model_meta(model_dir):
    """모델 폴더의 meta.json 을 읽는다. 학습 스크립트가 model.onnx 와 함께 만든다.

    Returns:
        dict: bev_size [가로, 세로], waypoint_dists_m [거리...], norm_m
    """
    with open(pathlib.Path(model_dir).expanduser() / 'meta.json') as f:
        meta = json.load(f)
    missing = {'bev_size', 'waypoint_dists_m', 'norm_m'} - set(meta)
    if missing:
        raise ValueError(f'{model_dir}/meta.json 에 {sorted(missing)} 가 없습니다')
    return meta
