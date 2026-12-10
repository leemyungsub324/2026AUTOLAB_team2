#!/usr/bin/env python3
"""LiDAR 스캔이 찍힌 뒤 몇 ms 만에 바퀴로 가는 명령(/ackermann_cmd)이 나오는지 잰다.

    export ROS_DOMAIN_ID=2
    source install/setup.bash
    python3 scripts/latency_report.py --live              # 차에서 실시간. 5초마다 요약. Ctrl-C 로 끝
    python3 scripts/latency_report.py bags/lap1           # 녹화한 bag (all 프리셋)

지연 = (스캔 뒤 첫 /ackermann_cmd 를 받은 시각) − (/scan 의 header.stamp)
- 스캔 처리(scan_filter → 제어기 → mode_manager → ackermann_mux) 전체가 들어간다.
- 시계가 같아야 한다. --live 는 반드시 차(Jetson)에서 돌린다. 노트북에서 돌리면 두 컴퓨터의
  시계 차이가 지연에 섞인다. bag 은 차에서 녹화한 것만 쓴다.
- 자율주행(RB) 중인 구간만 의미가 있다. 조이스틱(LB) 명령은 스캔과 상관없이 나온다.
- 주의: TEA 드라이버의 header.stamp 가 스캔 시작인지 끝인지 아직 확인하지 않았다. 시작이면
  한 바퀴 회전 시간(30 Hz 에서 33 ms, 20 Hz 에서 50 ms)이 더해져 보인다.
"""
import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src' / 'control'))
from control.core.drive_stats import latency_summary, scan_to_cmd_latency  # noqa: E402

SCAN = '/scan'
CMD_TOPICS = ['/ackermann_cmd', '/drive']   # 앞에 있는 것을 쓴다


def print_summary(label, lat):
    s = latency_summary(lat)
    if s['n'] == 0:
        print(f'{label}: 짝을 지은 스캔이 없다 (자율주행 명령이 나왔는지 확인)')
        return
    print(f'{label}: 스캔 {s["n"]}개  평균 {s["mean"] * 1e3:.1f} ms  중앙 {s["p50"] * 1e3:.1f}  '
          f'p95 {s["p95"] * 1e3:.1f}  최대 {s["max"] * 1e3:.1f}')


def from_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if SCAN not in types:
        raise SystemExit(f'{SCAN} 이 없는 bag 이다 (lidar 나 all 프리셋으로 뜬다). 있는 토픽: {sorted(types)}')
    scan_type = get_message(types[SCAN])
    stamps, cmds = [], {t: [] for t in CMD_TOPICS if t in types}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[SCAN] + list(cmds)))
    while reader.has_next():
        name, data, t_rec = reader.read_next()
        if name == SCAN:
            h = deserialize_message(data, scan_type).header.stamp
            stamps.append(h.sec + h.nanosec * 1e-9)
        else:
            cmds[name].append(t_rec * 1e-9)
    for topic, times in cmds.items():
        print_summary(f'{SCAN} → {topic}', scan_to_cmd_latency(stamps, times))


def live(period_s):
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class LatencyNode(Node):
        def __init__(self):
            super().__init__('latency_report')
            self.stamps, self.cmds = [], []
            self.create_subscription(LaserScan, SCAN, self.on_scan, qos_profile_sensor_data)
            self.create_subscription(AckermannDriveStamped, CMD_TOPICS[0], self.on_cmd, 10)
            self.create_timer(period_s, self.report)

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_scan(self, msg):
            self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

        def on_cmd(self, _msg):
            self.cmds.append(self.now())

        def report(self):
            print_summary(f'최근 {period_s:.0f}초', scan_to_cmd_latency(self.stamps, self.cmds))
            self.stamps, self.cmds = self.stamps[-1:], []

    rclpy.init()
    node = LatencyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?', help='bag 폴더. 없으면 --live')
    ap.add_argument('--live', action='store_true', help='실시간으로 잰다 (차에서)')
    ap.add_argument('--period', type=float, default=5.0, help='--live 요약 주기 (초)')
    args = ap.parse_args()
    if args.live:
        live(args.period)
    elif args.bag:
        from_bag(pathlib.Path(args.bag).expanduser())
    else:
        ap.error('bag 폴더를 주거나 --live 를 쓴다')


if __name__ == '__main__':
    main()
