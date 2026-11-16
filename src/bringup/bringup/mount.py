"""mount.yaml 의 판 위치(실측)와 판 위 센서 위치(도면)를 더해 base_link 기준 센서 위치를 만든다."""
import pathlib

import yaml

POSE_KEYS = ('x', 'y', 'z', 'yaw', 'pitch', 'roll')


def load_mount(config_dir):
    with open(pathlib.Path(config_dir) / 'mount.yaml') as f:
        return yaml.safe_load(f)


def sensor_pose(mount, sensor):
    """base_link → 센서의 위치와 자세. sensor 는 'laser' 또는 'camera'.

    판은 차에 수평으로 붙어 있다고 본다. 그래서 위치만 더하고 각도는 도면 값을 그대로 쓴다.
    """
    on_plate = mount[f'{sensor}_on_plate']
    pose = {key: float(on_plate[key]) for key in POSE_KEYS}
    pose['x'] += float(mount['plate']['x'])
    pose['z'] += float(mount['plate']['z'])
    return pose
