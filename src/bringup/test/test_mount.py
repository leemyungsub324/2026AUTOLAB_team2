"""장착 위치(mount.yaml)와 그것에서 나온 설계 파라미터가 서로 맞는지 검사한다.

mount.yaml 의 *_on_plate 는 도면(auto_lab_assembly.step)에서, plate 는 차에서 잰 값이다.
근거와 계산은 docs/hardware.md 에 있다.
"""
import pathlib

import numpy as np
import pytest
import yaml

from bringup.mount import load_mount, sensor_pose
from perception.calib_io import load_ost
from perception.core.camera import ground_homography, image_to_ground, scale_intrinsics

CONFIG = pathlib.Path(__file__).parents[1] / 'config'
MOUNT = load_mount(CONFIG)
TEA_LASER_HEIGHT = 0.0564   # 데이터시트: 바닥면에서 레이저 평면까지
TEA_HEIGHT = 0.082          # 데이터시트: 전체 높이
IMAGE_SIZE = (640, 400)     # camera.yaml 의 3×3 비닝 결과


def safe(node):
    with open(CONFIG / 'safe.yaml') as f:
        return yaml.safe_load(f)[node]['ros__parameters']


def test_sensor_pose_adds_the_plate_offset():
    laser = sensor_pose(MOUNT, 'laser')
    assert laser['x'] == pytest.approx(MOUNT['plate']['x'] + MOUNT['laser_on_plate']['x'])
    assert laser['z'] == pytest.approx(MOUNT['plate']['z'] + MOUNT['laser_on_plate']['z'])
    assert laser['y'] == 0.0 and laser['yaw'] == 0.0


def test_laser_height_is_seat_plus_datasheet_emission_height():
    seat = MOUNT['laser_on_plate']['z'] - TEA_LASER_HEIGHT
    assert seat == pytest.approx(0.0032)   # 도면의 TEA 좌석면


def test_camera_is_above_the_lidar():
    # 카메라가 LiDAR 머리 위로 넘겨 본다. 좌석면에서 TEA 꼭대기까지 82 mm.
    lidar_top = MOUNT['laser_on_plate']['z'] - TEA_LASER_HEIGHT + TEA_HEIGHT
    assert MOUNT['camera_on_plate']['z'] > lidar_top


def test_lane_detector_camera_pose_agrees_with_the_mount():
    # safe.yaml 값은 rosbag 으로 추정해 고칠 수 있다. 도면과 이만큼 다르면 마운트가 움직인 것이다.
    camera = sensor_pose(MOUNT, 'camera')
    params = safe('lane_detector')
    assert params['cam_height_m'] == pytest.approx(camera['z'], abs=0.03)
    assert params['cam_x_m'] == pytest.approx(camera['x'], abs=0.05)
    assert params['cam_pitch_deg'] == pytest.approx(np.degrees(camera['pitch']), abs=3.0)


def test_camera_sees_the_ground_before_the_second_waypoint():
    # 영상 맨 아래 가운데가 보는 지면이 가장 가까운 지면이다. 첫 waypoint 는 중심선을 늘려서
    # 구할 수 있지만, 둘째 waypoint 부터는 실제로 보이는 지면 위에 있어야 한다.
    params = safe('lane_detector')
    K, _, calib_size = load_ost(CONFIG / 'ost.yaml')
    H = ground_homography(
        scale_intrinsics(K, calib_size, IMAGE_SIZE),
        params['cam_pitch_deg'], params['cam_height_m'], params['cam_x_m'])
    nearest_x = image_to_ground([[IMAGE_SIZE[0] / 2, IMAGE_SIZE[1] - 1]], H)[0, 0]
    assert nearest_x < params['waypoint_dists_m'][1]


def test_aeb_margin_covers_at_least_the_plate_in_front_of_the_lidar():
    plate_front = 0.100   # 도면: 판 앞끝 x
    assert safe('mode_manager')['ttc_margin'] >= plate_front - MOUNT['laser_on_plate']['x']
