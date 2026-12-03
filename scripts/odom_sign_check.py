#!/usr/bin/env python3
"""/odom 속도 부호가 어디서 뒤집히는지 판정한다. 바퀴를 띄우고 앞으로 명령하는 동안 쓴다.

    export ROS_DOMAIN_ID=2
    source ~/2026AUTOLAB_team2/install/setup.bash       # vesc_msgs 가 필요하다
    python3 scripts/odom_sign_check.py --live            # 10초 동안 듣는다. 그동안 앞으로 명령
    python3 scripts/odom_sign_check.py bags/odom_sign_1  # 녹화한 bag (record_bag.sh motor)

세 값의 부호를 보고 경우 번호를 출력한다 (docs/archive/week13_CONTROL.md 1-1 표).
  ① /commands/motor/speed        보낸 ERPM
  ② /sensors/core state.speed    VESC 가 잰 ERPM
  ③ /odom twist.twist.linear.x   odom 속도
"""
import argparse
import pathlib
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src' / 'control'))
from control.core.odom_sign import CASES, classify_sign_case, driving_medians  # noqa: E402

CMD, CORE, ODOM = '/commands/motor/speed', '/sensors/core', '/odom'


def value(topic, msg):
    if topic == CMD:
        return msg.data
    if topic == CORE:
        return msg.state.speed
    return msg.twist.twist.linear.x


def read_bag(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in (CMD, CORE, ODOM) if t in types]))
    out = {CMD: [], CORE: [], ODOM: []}
    while reader.has_next():
        name, data, stamp = reader.read_next()
        out[name].append((stamp / 1e9, value(name, deserialize_message(data, get_message(types[name])))))
    return out


def listen(duration):
    import rclpy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64
    from vesc_msgs.msg import VescStateStamped

    rclpy.init()
    node = rclpy.create_node('odom_sign_check')
    out = {CMD: [], CORE: [], ODOM: []}
    for topic, msg_type in ((CMD, Float64), (CORE, VescStateStamped), (ODOM, Odometry)):
        node.create_subscription(
            msg_type, topic, lambda m, t=topic: out[t].append((time.monotonic(), value(t, m))), 10)
    print(f'{duration:.0f}초 동안 듣는다. 바퀴를 띄우고 앞으로 명령하세요.')
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?', help='bag 경로. 없으면 --live')
    ap.add_argument('--live', action='store_true', help='지금 도는 토픽을 듣는다')
    ap.add_argument('--duration', type=float, default=10.0, help='--live 로 들을 시간 (초)')
    ap.add_argument('--min-erpm', type=float, default=300.0, help='이보다 작은 |보낸 ERPM| 은 정지로 본다')
    ap.add_argument('--min-count', type=int, default=10, help='판정에 필요한 최소 샘플 수')
    args = ap.parse_args()
    if not args.live and not args.bag:
        ap.error('bag 경로를 주거나 --live 를 쓴다')

    msgs = listen(args.duration) if args.live else read_bag(pathlib.Path(args.bag).expanduser())
    for topic in (CMD, CORE, ODOM):
        print(f'  {topic:24s} {len(msgs[topic]):5d}개')
    missing = [t for t in (CMD, CORE, ODOM) if not msgs[t]]
    if missing:
        raise SystemExit(f'메시지가 없는 토픽: {missing}. 드라이버가 떠 있는지, bag 이면 motor 프리셋인지 본다')

    arrays = [np.array(msgs[t]).T for t in (CMD, CORE, ODOM)]
    medians = driving_medians(*arrays[0], *arrays[1], *arrays[2], args.min_erpm, args.min_count)
    case = classify_sign_case(*medians)
    labels = ('① 보낸 ERPM', '② VESC ERPM', '③ odom m/s')
    for label, m in zip(labels, medians):
        print(f'  {label:12s} {m:+10.2f}' if np.isfinite(m) else f'  {label:12s}        없음')
    print(f'\n경우 {case}: {CASES[case]}')


if __name__ == '__main__':
    main()
