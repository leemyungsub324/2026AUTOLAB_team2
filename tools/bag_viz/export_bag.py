#!/usr/bin/env python3
"""rosbag 하나를 bag 뷰어(Claude 아티팩트)가 읽는 파일 하나로 바꾼다.

    source install/setup.bash            # msgs/LaneState 가 필요하다 (zsh 는 bash -c 로)
    python3 tools/bag_viz/export_bag.py ~/2026AUTOLAB_bags/1201_2018
    → ~/2026AUTOLAB_bags/1201_2018/1201_2018.viz.json.gz

담는 것
- 라이다 /scan_filtered: 실제 거리(mm, uint16, 0 = 무효 빔)를 --scan-hz 로 솎아서
- mode_manager core 리플레이 결과(이 레포의 지금 코드, 감시 타이머 포함): 멈춘 이유, 벽·장애물 판단, 경로 TTC
- /mode, /drive, /ackermann_cmd, /odom, VESC IMU 자이로, /lane_state, 조이스틱 RB·LB
- 카메라는 영상 없이 통계만: 포화 비율, 바닥 밝기, 테이프 후보 픽셀, 지금 HSV 로 다시 돌린 차선 검출

ROS 노드가 아니다. bag 파일만 읽으므로 ROS_DOMAIN_ID 와 상관없다.
"""
import argparse
import base64
import collections
import dataclasses
import datetime
import gzip
import json
import pathlib
import struct
import subprocess
import sys

import cv2
import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / 'src' / 'mode_manager'), str(REPO / 'src' / 'perception')]

from mode_manager.core.aeb import path_ttc, valid_ratio  # noqa: E402
from mode_manager.core.fsm import Mode  # noqa: E402
from mode_manager.core.manager import ManagerParams, ModeManager  # noqa: E402
from mode_manager.core.observe import observe  # noqa: E402
from perception.calib_io import load_ost  # noqa: E402
from perception.core.camera import bev_maps, scale_intrinsics  # noqa: E402
from perception.core.lane import LaneParams, lane_mask, lane_waypoints  # noqa: E402

FORMAT = 'autolab-bag-viz'
VERSION = 1
RB_BUTTON, LB_BUTTON = 5, 4
GYRO_LAG_S = 0.14          # 서보 명령 → 실제 회전 지연 (1201 bag 실측)
FLOOR_ROWS = (0.5, 0.9)    # 영상에서 바닥이 보이는 세로 구간 (비율). 아래 10% 는 범퍼
SAT_V = 250
V_HIST_BINS = 32


PROFILE_LAYERS = {   # stack.launch.py 와 같은 순서로 덮어쓴다
    'safe': ['safe.yaml'], 'fast': ['safe.yaml', 'fast.yaml'], 'sim': ['safe.yaml', 'sim.yaml'],
    'super_fast': ['safe.yaml', 'fast.yaml', 'super_fast.yaml'],
}


def load_section(config_dir, node, profile='safe'):
    values = {}
    for name in PROFILE_LAYERS[profile]:
        with open(config_dir / name) as f:
            values.update((yaml.safe_load(f).get(node) or {}).get('ros__parameters', {}))
    return values


def make_params(cls, values, **overrides):
    names = {f.name for f in dataclasses.fields(cls)}
    return cls(**{**{k: v for k, v in values.items() if k in names}, **overrides})


def vesc_header(data):
    """VESC 메시지 CDR 에서 header 다음 float64 가 시작하는 위치."""
    length = struct.unpack_from('<I', data, 12)[0]
    end = 16 + length
    return 4 + ((end - 4 + 7) // 8) * 8


def segments(times, pressed):
    out, start = [], None
    for t, on in zip(times, pressed):
        if on and start is None:
            start = t
        if not on and start is not None:
            out.append([start, t])
            start = None
    if start is not None and times:
        out.append([start, times[-1]])
    return out


def change_points(times, values):
    t_out, v_out = [], []
    for t, v in zip(times, values):
        if not v_out or v_out[-1] != v:
            t_out.append(t)
            v_out.append(v)
    return {'t': t_out, 'v': v_out}


def rnd(values, digits=3):
    return [None if v is None or not np.isfinite(v) else round(float(v), digits) for v in values]


def decimate(times, hz):
    """times 에서 1/hz 간격으로 고른 인덱스."""
    keep, last = [], None
    for i, t in enumerate(times):
        slot = int(np.floor(t * hz))   # 1/hz 칸마다 첫 메시지. 간격이 흔들려도 칸을 건너뛰지 않는다
        if slot != last:
            keep.append(i)
            last = slot
    return keep


def read_bag(bag, image_every):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    data = collections.defaultdict(list)
    image_count = 0
    while reader.has_next():
        name, raw, stamp = reader.read_next()
        t = stamp * 1e-9
        kind = types[name]
        if kind == 'vesc_msgs/msg/VescImuStamped':
            values = struct.unpack_from('<16d', raw, vesc_header(raw))
            data['imu'].append((t, values[8]))          # angular_velocity.z (deg/s)
            continue
        if kind.startswith('vesc_msgs') or name in ('/tf_static', '/flir_camera/camera_info'):
            continue
        if kind == 'sensor_msgs/msg/Image':
            image_count += 1
            if image_count % image_every:
                continue
        msg = deserialize_message(raw, get_message(kind))
        if kind == 'sensor_msgs/msg/Image':
            data['image'].append((t, msg))
        elif name == '/scan_filtered':
            data['scan'].append((t, msg.angle_min, msg.angle_increment,
                                 np.array(msg.ranges, dtype=float)))
        elif kind == 'ackermann_msgs/msg/AckermannDriveStamped':
            data[name].append((t, msg.drive.speed, msg.drive.steering_angle))
        elif name == '/odom':
            data['odom'].append((t, msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        elif name == '/mode':
            data['mode'].append((t, msg.data))
        elif name == '/joy':
            buttons = list(msg.buttons)
            data['joy'].append((t, buttons[RB_BUTTON] if len(buttons) > RB_BUTTON else 0,
                                buttons[LB_BUTTON] if len(buttons) > LB_BUTTON else 0))
        elif name == '/lane_state':
            ys = list(msg.y)
            data['lane'].append((t, bool(msg.valid), int(msg.num_lines),
                                 ys[len(ys) // 2] if ys else None))
    return data, types


def replay(data, p):
    """mode_manager core 를 bag 순서대로 다시 돌린다. 감시 타이머도 흉내 낸다."""
    events = []
    for i, (t, _, _, _) in enumerate(data['scan']):
        events.append((t, 1, 'scan', i))
    for t, valid, *_ in data['lane']:
        events.append((t, 1, 'lane', valid))
    for t, v, _ in data['odom']:
        events.append((t, 1, 'odom', v))
    for topic, mode in (('/drive_wall', Mode.WALL), ('/drive_gap', Mode.GAP),
                        ('/drive_lane', Mode.LANE)):
        for t, speed, steer in data[topic]:
            events.append((t, 1, 'cmd', (mode, steer, speed)))
    times = [e[0] for e in events]
    for t in np.arange(min(times), max(times), 1.0 / p.watchdog_rate_hz):
        events.append((t, 0, 'tick', None))
    events.sort(key=lambda e: (e[0], e[1]))

    manager = ModeManager(p)
    outputs, per_scan = [], {}
    for t, _, kind, value in events:
        if kind == 'scan':
            _, a0, inc, ranges = data['scan'][value]
            angles = a0 + inc * np.arange(ranges.size)
            steer = manager._last_steer
            manager.on_scan(ranges, angles, t)
            obs = observe(ranges, angles, False, p)
            per_scan[value] = (  # manager.on_scan 과 같은 인자로 셈한다
                valid_ratio(ranges, angles, p.ttc_fov_deg),
                path_ttc(ranges, angles, manager._current_speed(t), np.tan(steer) / p.wheelbase,
                         p.ttc_half_width, p.lidar_x, p.ttc_margin),
                steer, obs.left_wall, obs.right_wall, obs.obstacle_ahead,
                obs.obstacle_alongside, manager.fsm.mode.value)
        elif kind == 'lane':
            manager.on_lane(value, t)
        elif kind == 'odom':
            manager.on_odom(value, t)
        elif kind == 'cmd':
            if manager.on_command(*value, t):
                outputs.append((t, manager.output(t)))
        elif manager.republish_due(t):
            outputs.append((t, manager.output(t)))
    return outputs, per_scan


def image_stats(images, lane_p, calib, hsv_low, hsv_high):
    K, D, calib_size = calib
    maps = None
    rows = collections.defaultdict(list)
    hist = np.zeros(V_HIST_BINS)
    low, high = np.array(hsv_low, np.uint8), np.array(hsv_high, np.uint8)
    for t, msg in images:
        raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == 'bayer_rggb8':
            img = cv2.cvtColor(raw, cv2.COLOR_BayerBG2BGR)   # cv_bridge 와 같은 변환
        elif msg.encoding == 'rgb8':
            img = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
        else:
            img = raw[..., :3].copy()
        h = img.shape[0]
        floor = cv2.cvtColor(img[int(h * FLOOR_ROWS[0]):int(h * FLOOR_ROWS[1])], cv2.COLOR_BGR2HSV)
        value = floor[..., 2]
        hist += np.histogram(value, bins=V_HIST_BINS, range=(0, 256))[0]
        tape = cv2.inRange(floor, low, high) > 0
        if maps is None:
            size = (img.shape[1], img.shape[0])
            maps = bev_maps(scale_intrinsics(K, calib_size, size), D, size,
                            lane_p.cam_pitch_deg, lane_p.cam_height_m, lane_p.cam_x_m,
                            lane_p.bev_x_range_m, lane_p.bev_y_range_m, lane_p.bev_res_m)
        bev = cv2.remap(img, *maps, cv2.INTER_LINEAR)
        _, _, valid, num_lines = lane_waypoints(lane_mask(bev, lane_p), lane_p)
        rows['t'].append(t)
        rows['sat'].append(float(np.mean(value >= SAT_V)))
        rows['v_mean'].append(float(value.mean()))
        rows['tape_px'].append(int(tape.sum()))
        rows['lane_valid'].append(bool(valid))
        rows['lane_n'].append(int(num_lines))
    size = [int(images[0][1].width), int(images[0][1].height)] if images else [0, 0]
    return rows, hist, size


def git_head():
    try:
        return subprocess.run(['git', '-C', str(REPO), 'rev-parse', '--short', 'HEAD'],
                              capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return ''


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', type=pathlib.Path)
    parser.add_argument('-o', '--output', type=pathlib.Path,
                        help='기본: <bag>/<bag 이름>.viz.json.gz (.json 으로 끝나면 압축하지 않는다)')
    parser.add_argument('--scan-hz', type=float, default=10.0, help='라이다를 이 주기로 솎는다')
    parser.add_argument('--beam-step', type=int, default=1, help='빔을 이 간격으로 솎는다')
    parser.add_argument('--image-every', type=int, default=4, help='영상 N 장마다 1장 통계')
    parser.add_argument('--config', type=pathlib.Path, default=REPO / 'src' / 'bringup' / 'config',
                        help='리플레이에 쓸 safe.yaml 폴더. 기본은 레포의 지금 값')
    parser.add_argument('--profile', choices=sorted(PROFILE_LAYERS), default='fast',
                        help='mode_manager 리플레이 프로필 (safe.yaml 위에 덮어쓴다). 기본은 launch 기본과 같은 fast')
    args = parser.parse_args()

    bag = args.bag.expanduser().resolve()
    out = args.output or bag / f'{bag.name}.viz.json.gz'
    print(f'읽는 중: {bag}')
    data, types = read_bag(bag, args.image_every)
    if not data['scan']:
        sys.exit('/scan_filtered 가 없다. record_bag.sh 의 all 또는 lidar 프리셋으로 녹화한 bag 인지 확인한다.')

    t0 = min(v[0][0] for v in data.values() if v)
    t_end = max(v[-1][0] for v in data.values() if v)
    rel = (lambda t: round(t - t0, 3))

    manager_p = make_params(ManagerParams, load_section(args.config, 'mode_manager', args.profile))
    lane_values = load_section(args.config, 'lane_detector')
    calib_file = bag / 'config' / 'ost.yaml'
    if not calib_file.exists():
        calib_file = args.config / 'ost.yaml'
    lane_p = make_params(LaneParams, lane_values, calib_file=str(calib_file))

    print('mode_manager 리플레이 중')
    outputs, per_scan = replay(data, manager_p)

    print('라이다 정리 중')
    scans = data['scan']
    keep = decimate([s[0] for s in scans], args.scan_hz)
    n_beams = scans[0][3][::args.beam_step].size
    packed = np.zeros((len(keep), n_beams), dtype='<u2')
    for row, i in enumerate(keep):
        r = scans[i][3][::args.beam_step]
        mm = np.where(np.isfinite(r), np.clip(np.round(r * 1000.0), 1, 65535), 0)
        packed[row] = mm.astype('<u2')
    flags = [per_scan[i] for i in keep]

    print('카메라 통계 중')
    img_rows, v_hist, img_size = image_stats(
        data['image'], lane_p, load_ost(lane_p.calib_file), lane_p.hsv_low, lane_p.hsv_high)

    joy_t = [rel(t) for t, *_ in data['joy']]
    imu = np.array(data['imu']) if data['imu'] else np.zeros((0, 2))
    odom = np.array(data['odom']) if data['odom'] else np.zeros((0, 3))
    bias = 0.0
    if len(imu) and len(odom):
        still = np.abs(np.interp(imu[:, 0], odom[:, 0], odom[:, 1])) < 0.005
        if still.sum() > 20:
            z = imu[still, 1]
            bias = float(np.median(z[np.abs(z - np.median(z)) < 2.0]))
    odom_keep = decimate(list(odom[:, 0]), 25.0) if len(odom) else []
    imu_keep = decimate(list(imu[:, 0]), 25.0) if len(imu) else []

    record_info = {}
    info = bag / 'record_info.txt'
    if info.exists():
        for line in info.read_text().splitlines():
            if ':' in line:
                k, v = line.split(':', 1)
                record_info[k.strip()] = v.strip()

    out_t = [t for t, _ in outputs]
    doc = {
        'format': FORMAT, 'version': VERSION,
        'meta': {
            'bag': bag.name, 'record_info': record_info,
            'start_epoch': t0, 'duration_s': round(t_end - t0, 3),
            'topics': sorted(types), 'exported_at': datetime.datetime.now().isoformat(timespec='seconds'),
            'export_git': git_head(), 'scan_hz': args.scan_hz, 'beam_step': args.beam_step,
            'image_every': args.image_every, 'profile': args.profile, 'gyro_bias_deg_s': round(bias, 3),
            'gyro_lag_s': GYRO_LAG_S,
        },
        'params': {
            'wheelbase': manager_p.wheelbase, 'lidar_x': manager_p.lidar_x,
            'path_half_width': manager_p.ttc_half_width, 'ttc_margin': manager_p.ttc_margin,
            'ttc_fov_deg': manager_p.ttc_fov_deg, 'ttc_engage_s': manager_p.ttc_engage_s,
            'wall_window_deg': manager_p.wall_window_deg, 'wall_max_dist': manager_p.wall_max_dist,
            'alongside': [manager_p.alongside_x_behind, manager_p.alongside_x_ahead,
                          manager_p.alongside_half_width],
            'corridor_width': manager_p.corridor_width, 'd_obs': manager_p.d_obs,
            'max_steer_deg': manager_p.max_steer_deg,
            # 오른쪽 한계를 따로 두는 브랜치(MS_1201)도 있다. 없으면 좌우가 같다.
            'max_steer_right_deg': getattr(manager_p, 'max_steer_right_deg',
                                           manager_p.max_steer_deg),
            'hsv_low': list(lane_p.hsv_low), 'hsv_high': list(lane_p.hsv_high),
        },
        'joy': {'rb': segments(joy_t, [b[1] for b in data['joy']]),
                'lb': segments(joy_t, [b[2] for b in data['joy']])},
        'mode': change_points([rel(t) for t, _ in data['mode']], [m for _, m in data['mode']]),
        'replay': {
            'mode': change_points([rel(t) for t in out_t], [o.mode.value for _, o in outputs]),
            'reason': change_points([rel(t) for t in out_t], [o.reason for _, o in outputs]),
            # 녹화된 제어기 명령을 넣었을 때 지금 코드가 낼 /drive (속도 m/s, 조향 rad). 녹화된 'drive' 와 비교한다
            'speed': rnd([o.speed for _, o in outputs]), 'steer': rnd([o.steer for _, o in outputs], 4),
            't': [rel(t) for t in out_t],
        },
        'drive': {k: v for k, v in zip(('t', 'speed', 'steer'), zip(*[
            (rel(t), round(s, 3), round(a, 4)) for t, s, a in data['/drive']]))} if data['/drive'] else {},
        'ackermann': {k: v for k, v in zip(('t', 'speed', 'steer'), zip(*[
            (rel(t), round(s, 3), round(a, 4)) for t, s, a in data['/ackermann_cmd']]))}
        if data['/ackermann_cmd'] else {},
        'odom': {'t': [rel(odom[i, 0]) for i in odom_keep], 'v': rnd(odom[odom_keep, 1]),
                 'wz': rnd(odom[odom_keep, 2], 4)},
        'gyro': {'t': [rel(imu[i, 0] - GYRO_LAG_S) for i in imu_keep],
                 'wz': rnd(np.radians(imu[imu_keep, 1] - bias), 4)},
        'lane': {'t': [rel(r[0]) for r in data['lane']], 'valid': [r[1] for r in data['lane']],
                 'n': [r[2] for r in data['lane']], 'y_mid': rnd([r[3] for r in data['lane']])},
        'scan': {
            't': [rel(scans[i][0]) for i in keep],
            'angle_min': scans[0][1], 'angle_inc': scans[0][2] * args.beam_step, 'n': n_beams,
            'ranges_mm_b64': base64.b64encode(packed.tobytes()).decode('ascii'),
            'front_valid': rnd([f[0] for f in flags]), 'path_ttc': rnd([f[1] for f in flags]),
            'steer': rnd([f[2] for f in flags], 4),
            'wall_l': [bool(f[3]) for f in flags], 'wall_r': [bool(f[4]) for f in flags],
            'ahead': [bool(f[5]) for f in flags], 'alongside': [bool(f[6]) for f in flags],
        },
        'image': {
            'size': img_size, 'floor_rows': list(FLOOR_ROWS),
            't': [rel(t) for t in img_rows['t']], 'sat': rnd(img_rows['sat']),
            'v_mean': rnd(img_rows['v_mean'], 1), 'tape_px': img_rows['tape_px'],
            'lane_valid': img_rows['lane_valid'], 'lane_n': img_rows['lane_n'],
            'v_hist': (v_hist / max(v_hist.sum(), 1)).round(5).tolist(),
        },
    }
    text = json.dumps(doc, separators=(',', ':'))
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.suffix == '.gz':
        out.write_bytes(gzip.compress(text.encode(), compresslevel=6))
    else:
        out.write_text(text)
    print(f'저장: {out} ({out.stat().st_size / 1e6:.1f} MB, 스캔 {len(keep)}장, 영상 통계 {len(img_rows["t"])}장)')


if __name__ == '__main__':
    main()
