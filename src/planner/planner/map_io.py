"""지도와 설정 파일을 읽고 쓴다. 파일을 다루므로 core 밖에 둔다 (CLAUDE.md 규칙 1)."""
import csv
import pathlib

import cv2
import numpy as np
import yaml


def load_map(yaml_path):
    """map_server 형식(yaml + 이미지) → (free (H, W) bool, origin (x, y), res).

    trinary 규칙: p = (255 − 픽셀) / 255 (negate 면 반대). p < free_thresh 만 빈 칸이다.
    알 수 없는 칸(회색)은 빈 칸으로 치지 않는다.
    """
    yaml_path = pathlib.Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    img = cv2.imread(str(yaml_path.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(yaml_path.parent / meta['image'])
    p = img.astype(float) / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
    return p < float(meta['free_thresh']), tuple(meta['origin'][:2]), float(meta['resolution'])


def load_params(planner_yaml, vehicle_yaml, params_cls):
    cfg = yaml.safe_load(pathlib.Path(planner_yaml).read_text())
    vehicle = yaml.safe_load(pathlib.Path(vehicle_yaml).read_text())['vehicle']
    cfg.update(a_lat=vehicle['a_lat'], a_brake=vehicle['a_brake'])
    return params_cls(**cfg)


COLUMNS = ('x', 'y', 's', 'kappa', 'v')


def save_csv(path, plan):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for row in zip(*(plan[c] for c in COLUMNS)):
            w.writerow([f'{v:.4f}' for v in row])


def load_csv(path):
    """raceline.csv → {열 이름: (N,) 배열}."""
    data = np.genfromtxt(path, delimiter=',', names=True)
    return {c: np.asarray(data[c], dtype=float) for c in COLUMNS}
