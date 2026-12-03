#!/usr/bin/env python3
"""원돌이 bag 에서 서보 값마다 실제 회전 반경과 조향각을 계산한다.

    ./scripts/record_bag.sh motor circle1        # 드라이버만 띄운 채 녹화
    python3 scripts/circle_report.py bags/circle1  # (bash 에서 source install/setup.bash 후)

VESC 드라이버가 실제로 보낸 서보 값(/sensors/servo_position_command, servo_min/max 로 자른 뒤)이 --min-s 초 이상 같은 구간마다
    반경 R = 바퀴 속도(/odom) ÷ 자이로 회전 속도(/sensors/imu z)
    조향각 δ = atan(wheelbase ÷ R)
를 낸다. 각 구간 앞 --settle-s 초는 서보가 움직이는 중이라 뺀다.
wheelbase 와 게인은 bag 폴더의 config/(record_bag.sh 가 남긴 것)에서 읽는다.
줄자로 잰 지름 D 가 있으면 δ = atan(wheelbase ÷ (D/2)) 와 비교한다. 바퀴가 미끄러지면 odom 이 커서 R 이 커 보인다.
ROS 노드가 아니다. bag 파일만 읽으므로 ROS_DOMAIN_ID 와 상관없다.
"""
import argparse
import pathlib
import struct

import numpy as np
import yaml


def vesc_header(data):
    """VESC 메시지 CDR 에서 header 다음 float64 가 시작하는 위치 (tools/bag_viz/export_bag.py 와 같다)."""
    length = struct.unpack_from('<I', data, 12)[0]
    end = 16 + length
    return 4 + ((end - 4 + 7) // 8) * 8


def read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    servo, imu, odom = [], [], []
    while reader.has_next():
        name, raw, stamp = reader.read_next()
        t = stamp * 1e-9
        if name == '/sensors/imu':
            imu.append((t, struct.unpack_from('<16d', raw, vesc_header(raw))[8]))  # deg/s
        elif name == '/sensors/servo_position_command':
            servo.append((t, deserialize_message(raw, get_message(types[name])).data))
        elif name == '/odom':
            odom.append((t, deserialize_message(raw, get_message(types[name])).twist.twist.linear.x))
    for label, rows in (('/sensors/servo_position_command', servo), ('/sensors/imu', imu), ('/odom', odom)):
        if not rows:
            raise SystemExit(f'{label} 가 bag 에 없습니다. record_bag.sh motor 로 녹화하세요.')
    return np.array(servo), np.array(imu), np.array(odom)


def car_config(bag):
    config = pathlib.Path(bag) / 'config'
    if not config.is_dir():
        config = pathlib.Path(__file__).resolve().parents[1] / 'src' / 'bringup' / 'config'
    vesc = yaml.safe_load((config / 'vesc.yaml').read_text())
    motor = yaml.safe_load((config / 'motor_3300.yaml').read_text())['/**']['ros__parameters']
    return (vesc['vesc_to_odom_node']['ros__parameters']['wheelbase'],
            motor['steering_angle_to_servo_gain'], motor['steering_angle_to_servo_offset'], config)


def segments(servo, tol, min_s):
    """서보 값이 tol 안에서 min_s 초 이상 그대로인 구간 (시작, 끝, 값)."""
    out, start = [], 0
    for i in range(1, len(servo) + 1):
        if i == len(servo) or abs(servo[i, 1] - servo[start, 1]) > tol:
            if servo[i - 1, 0] - servo[start, 0] >= min_s:
                out.append((servo[start, 0], servo[i - 1, 0], float(np.median(servo[start:i, 1]))))
            start = i
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--min-s', type=float, default=3.0, help='서보 값이 이만큼 그대로여야 센다 (초)')
    ap.add_argument('--settle-s', type=float, default=1.0, help='구간 앞에서 버리는 시간 (초)')
    ap.add_argument('--min-speed', type=float, default=0.2, help='이보다 느린 샘플은 버린다 (m/s)')
    ap.add_argument('--tol', type=float, default=0.002, help='같은 서보 값으로 보는 범위')
    ap.add_argument('--lag-s', type=float, default=0.14, help='자이로가 서보 명령보다 늦는 시간 (1201 bag 실측)')
    args = ap.parse_args()

    wheelbase, gain, offset, config = car_config(args.bag)
    servo, imu, odom = read(args.bag)
    imu[:, 0] -= args.lag_s
    v_at_imu = np.interp(imu[:, 0], odom[:, 0], odom[:, 1])
    still = np.abs(v_at_imu) < 0.005
    bias = float(np.median(imu[still, 1])) if still.sum() > 20 else 0.0
    wz = np.radians(imu[:, 1] - bias)
    t0 = servo[0, 0]

    print(f'config {config}: wheelbase {wheelbase} m, 서보 = {offset} + ({gain}) × δ, 자이로 바이어스 {bias:.2f} °/s')
    print(f'{"시각(s)":>12} {"서보":>6} {"게인으로 본 δ":>13} {"속도":>5} {"바퀴수":>5} {"반경 R":>7} {"실제 δ":>7}  방향')
    for start, end, value in segments(servo, args.tol, args.min_s):
        m = (imu[:, 0] > start + args.settle_s) & (imu[:, 0] < end) & (v_at_imu > args.min_speed)
        if m.sum() < 10:
            continue
        v, w = v_at_imu[m], wz[m]
        radius = float(np.median(v / np.maximum(np.abs(w), 1e-3)))
        turns = abs(np.trapz(w, imu[m, 0])) / (2 * np.pi)
        delta = np.degrees(np.arctan(wheelbase / radius))
        side = '왼쪽' if np.median(w) > 0 else '오른쪽'
        print(f'{start - t0:5.1f}~{end - t0:5.1f} {value:6.3f} {np.degrees((value - offset) / gain):12.1f}° '
              f'{np.median(v):5.2f} {turns:5.1f} {radius:6.2f}m {delta:6.1f}°  {side}')
    print('줄자로 잰 지름 D(뒷바퀴 축 가운데 기준)가 있으면: δ = atan(wheelbase ÷ (D/2))')


if __name__ == '__main__':
    main()
