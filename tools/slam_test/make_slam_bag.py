"""트랙 bag → slam_toolbox 에 바로 넣을 수 있는 bag.

녹화 bag 에는 /tf 가 없고, /odom 의 회전은 서보 명령으로 계산한 값이라 크게 틀어진다.
그래서 odom → base_link 를 "odom 속도(twist.linear.x) + VESC IMU 자이로 z" 로 다시 적분해 /tf 로 넣는다.

나오는 bag 의 토픽
  /scan_filtered  (frame laser, 그대로)
  /tf             odom → base_link  (속도 + 자이로)
  /tf_static      base_link → laser (원본 bag 의 것, 없으면 mount 값 x 0.27 z 0.1536)

ROS 패키지가 아니다. bag 파일만 읽으므로 ROS_DOMAIN_ID 와 상관없다.
  bash -c 'source /opt/ros/humble/setup.bash && python3 tools/slam_test/make_slam_bag.py ~/2026AUTOLAB_bags/1203_1554'
  → ~/2026AUTOLAB_bags/slam/1203_1554_slam/
"""
import argparse
import pathlib
import shutil
import struct

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

STILL_SPEED = 0.005   # m/s, 이보다 느리면 정지로 보고 자이로 바이어스를 잰다
TF_HZ = 50.0          # odom TF 발행 주기


def vesc_header(data):
    """VESC 메시지 CDR 에서 header 다음 float64 가 시작하는 위치 (tools/bag_viz 와 같다)."""
    length = struct.unpack_from('<I', data, 12)[0]
    end = 16 + length
    return 4 + ((end - 4 + 7) // 8) * 8


def open_reader(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    return r


def read(bag, scan_topic):
    r = open_reader(bag)
    odom, imu, scans, tf_static = [], [], [], []
    while r.has_next():
        topic, raw, t = r.read_next()
        if topic == '/odom':
            m = deserialize_message(raw, Odometry)
            odom.append((t, m.twist.twist.linear.x))
        elif topic == '/sensors/imu':
            imu.append((t, struct.unpack_from('<16d', raw, vesc_header(raw))[8]))   # angular_velocity.z, deg/s
        elif topic == scan_topic:
            scans.append((t, raw))
        elif topic == '/tf_static':
            tf_static.append((t, raw))
    return np.array(odom, dtype=float), np.array(imu, dtype=float), scans, tf_static


def integrate(odom, imu, gyro_lag):
    """(t_ns, x, y, yaw) 를 TF_HZ 간격으로. 자이로 바이어스는 정지 구간 중앙값."""
    t_od, v = odom[:, 0], odom[:, 1]
    t_imu = imu[:, 0] - gyro_lag * 1e9
    still = np.abs(np.interp(t_imu, t_od, v)) < STILL_SPEED
    bias = float(np.median(imu[still, 1])) if still.sum() > 20 else 0.0
    t0, t1 = max(t_od[0], t_imu[0]), min(t_od[-1], t_imu[-1])
    t = np.arange(t0, t1, 1e9 / TF_HZ)
    vv = np.interp(t, t_od, v)
    wz = np.radians(np.interp(t, t_imu, imu[:, 1]) - bias)
    dt = np.diff(t, prepend=t[0]) * 1e-9
    yaw = np.cumsum(wz * dt)
    x = np.cumsum(vv * np.cos(yaw) * dt)
    y = np.cumsum(vv * np.sin(yaw) * dt)
    return np.stack([t, x, y, yaw], 1), bias


def tf_msg(t_ns, x, y, yaw):
    ts = TransformStamped()
    ts.header.stamp.sec, ts.header.stamp.nanosec = int(t_ns // 1e9), int(t_ns % 1e9)
    ts.header.frame_id, ts.child_frame_id = 'odom', 'base_link'
    ts.transform.translation.x, ts.transform.translation.y = float(x), float(y)
    ts.transform.rotation.z, ts.transform.rotation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
    return TFMessage(transforms=[ts])


def default_static(t_ns):
    ts = TransformStamped()
    ts.header.stamp.sec, ts.header.stamp.nanosec = int(t_ns // 1e9), int(t_ns % 1e9)
    ts.header.frame_id, ts.child_frame_id = 'base_link', 'laser'
    ts.transform.translation.x, ts.transform.translation.z = 0.27, 0.1536
    ts.transform.rotation.w = 1.0
    return TFMessage(transforms=[ts])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('-o', '--out', help='출력 폴더 (기본: <bag 상위>/slam/<이름>_slam)')
    ap.add_argument('--scan', default='/scan_filtered')
    ap.add_argument('--gyro-lag', type=float, default=0.0, help='s, 자이로 시각을 이만큼 앞당긴다')
    ap.add_argument('--start', type=float, default=0.0, help='s, 이 시각(첫 odom 기준)부터 담는다')
    ap.add_argument('--end', type=float, default=1e9, help='s, 이 시각까지 담는다')
    a = ap.parse_args()
    bag = pathlib.Path(a.bag).expanduser().resolve()
    out = pathlib.Path(a.out) if a.out else bag.parent / 'slam' / f'{bag.name}_slam'
    if out.exists():
        shutil.rmtree(out)
    out.parent.mkdir(parents=True, exist_ok=True)

    odom, imu, scans, tf_static = read(bag, a.scan)
    pose, bias = integrate(odom, imu, a.gyro_lag)
    rel = (pose[:, 0] - pose[0, 0]) * 1e-9
    pose = pose[(rel >= a.start) & (rel <= a.end)]   # 자르기 전 적분이라 odom 좌표는 원래 bag 과 같다
    np.save(out.parent / f'{bag.name}_deadreckon.npy', pose)

    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(out), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, typ in ((a.scan, 'sensor_msgs/msg/LaserScan'), ('/tf', 'tf2_msgs/msg/TFMessage'),
                      ('/tf_static', 'tf2_msgs/msg/TFMessage')):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr'))

    t_first = int(pose[0, 0])
    if tf_static:
        w.write('/tf_static', tf_static[0][1], t_first)
    else:
        w.write('/tf_static', serialize_message(default_static(t_first)), t_first)
    events = [(int(p[0]), 'tf', p) for p in pose]
    events += [(t, 'scan', raw) for t, raw in scans if pose[0, 0] <= t <= pose[-1, 0]]
    events.sort(key=lambda e: (e[0], e[1] == 'scan'))   # 같은 시각이면 TF 먼저
    n_scan = 0
    for t, kind, data in events:
        if kind == 'tf':
            w.write('/tf', serialize_message(tf_msg(*data)), t)
        else:
            m = deserialize_message(data, LaserScan)
            m.header.stamp.sec, m.header.stamp.nanosec = int(t // 1e9), int(t % 1e9)   # 수신 시각으로 맞춘다
            w.write(a.scan, serialize_message(m), t)
            n_scan += 1
    del w
    dist = float(np.sum(np.hypot(*np.diff(pose[:, 1:3], axis=0).T)))
    print(f'{out}  scan {n_scan}, {(pose[-1,0]-pose[0,0])*1e-9:.0f} s, {dist:.1f} m, '
          f'gyro bias {bias:.3f} deg/s, total yaw {np.degrees(pose[-1,3]):.0f} deg')


if __name__ == '__main__':
    main()
