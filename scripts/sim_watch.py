#!/usr/bin/env python3
"""시뮬레이터 주행을 지켜보며 랩 타임과 멈춘 곳을 센다. 시뮬레이터와 우리 스택을 띄운 뒤 실행한다.

    source install/setup.bash          # zsh는 setup.zsh
    python3 scripts/sim_watch.py                     # 차를 시작점에 놓고 120초 감시. 멈추면 시작점으로 되돌린다
    python3 scripts/sim_watch.py --laps 3            # 3바퀴를 돌면 끝 (mission_plan: 3바퀴 연속 무충돌)
    python3 scripts/sim_watch.py --no-reset --on-stuck wait   # 지금 자리에서 그대로 지켜보기만
    python3 scripts/sim_watch.py --start -1.30 -0.5 -1.5708   # 다른 곳에서 출발 (x y yaw[rad])

도메인은 스크립트가 직접 2로 정한다. 끝나면 요약을 출력하고, 멈춤이 없었고 --laps 를 채웠으면 0으로 끝난다.
랩 판정과 멈춤 판정은 tools/sim_watch/record.py 에 있다 (pytest 로 검사한다).
"""
import argparse
import math
import os
import pathlib
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'tools'))
sys.path.insert(0, str(REPO / 'src' / 'bringup'))
from bringup.domain import ROS_DOMAIN_ID  # noqa: E402

os.environ['ROS_DOMAIN_ID'] = ROS_DOMAIN_ID  # rclpy.init 전에 정해야 한다

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from sim_watch.record import Gate, LapCounter, RunRecord, StuckDetector, StuckEvent  # noqa: E402

AUTOLAB_START = (4.70, -1.50, math.pi / 2)  # f1sim_ms maps/autolab_track.track.yaml 의 start


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--start', nargs=3, type=float, default=AUTOLAB_START, metavar=('X', 'Y', 'YAW'),
                    help='출발 자세이자 랩을 세는 출발선 (m, m, rad). 기본: autolab 트랙 시작점')
    ap.add_argument('--no-reset', action='store_true', help='시작할 때 차를 출발 자세로 옮기지 않는다')
    ap.add_argument('--duration', type=float, default=120.0, help='최대 감시 시간 (s)')
    ap.add_argument('--laps', type=int, default=0, help='이만큼 돌면 끝낸다. 0이면 duration 까지')
    ap.add_argument('--on-stuck', choices=['reset', 'wait', 'quit'], default='reset',
                    help='멈췄을 때: reset=출발 자세로 되돌림, wait=그대로 둠, quit=끝냄')
    ap.add_argument('--stuck-s', type=float, default=3.0, help='이만큼 계속 서 있으면 멈춤으로 센다 (s)')
    ap.add_argument('--speed-eps', type=float, default=0.05, help='이보다 느리면 서 있다고 본다 (m/s)')
    ap.add_argument('--gate-half-width', type=float, default=1.0,
                    help='출발선 반 길이 (m). 트랙 반대편이 같은 직선 위에 있으면 통로 폭보다 작게')
    ap.add_argument('--min-lap-dist', type=float, default=10.0, help='한 바퀴로 셀 최소 주행 거리 (m)')
    ap.add_argument('--print-every', type=float, default=1.0, help='상태 줄 출력 간격 (s). 0이면 끄기')
    ap.add_argument('--odom-topic', default='/ego_racecar/odom')
    return ap.parse_args()


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SimWatch(Node):

    def __init__(self, args):
        super().__init__('sim_watch')
        self.args = args
        x, y, yaw = args.start
        self.laps = LapCounter(Gate(x, y, yaw, args.gate_half_width), args.min_lap_dist)
        self.stuck = StuckDetector(args.stuck_s, args.speed_eps)
        self.record = RunRecord()
        self.t0 = time.monotonic()
        self.pose = None        # (x, y, yaw)
        self.speed = 0.0
        self.mode = '-'
        self.last_drive_mode = '-'
        self.mode_t = None
        self.stop_reason = ''
        self.quit = False
        self.reset_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(Odometry, args.odom_topic, self.on_odom, 10)
        self.create_subscription(String, '/mode', self.on_mode, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 100)

    def now(self):
        return time.monotonic() - self.t0

    def on_mode(self, msg):
        t = self.now()
        if self.mode_t is not None:
            self.record.add_mode_time(self.mode, t - self.mode_t)
        self.mode, self.mode_t = msg.data, t
        if msg.data != 'STOP':
            self.last_drive_mode = msg.data

    def on_log(self, msg):
        if msg.name == 'mode_manager' and msg.msg.startswith('STOP'):
            self.stop_reason = msg.msg

    def on_odom(self, msg):
        t = self.now()
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.speed = msg.twist.twist.linear.x
        self.record.max_speed = max(self.record.max_speed, self.speed)

        lap = self.laps.update(t, p.position.x, p.position.y)
        if lap is not None:
            self.get_logger().info(f'랩 {len(self.laps.laps)}: {lap:.1f} s')
            if self.args.laps and len(self.laps.laps) >= self.args.laps:
                self.quit = True

        if self.stuck.update(t, self.speed):
            x, y, yaw = self.pose
            event = StuckEvent(t, x, y, math.degrees(yaw) % 360.0, self.last_drive_mode,
                               self.stop_reason or '(STOP 로그 없음)')
            self.record.stucks.append(event)
            self.get_logger().warning(
                f'멈춤: ({x:.2f}, {y:.2f}) 직전 {event.mode}, {event.reason}')
            if self.args.on_stuck == 'reset':
                self.reset_to_start()
            elif self.args.on_stuck == 'quit':
                self.quit = True

    def wait_for_simulator(self, timeout_s):
        """/initialpose 구독자(gym_bridge)가 보일 때까지 기다린다."""
        end = time.monotonic() + timeout_s
        while self.reset_pub.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.reset_pub.get_subscription_count() > 0

    def reset_to_start(self):
        x, y, yaw = self.args.start
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.reset_pub.publish(msg)
        self.laps.reset(self.now())
        self.stuck.reset()
        self.stop_reason = ''
        self.get_logger().info(f'출발 자세로 되돌림: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

    def status_line(self):
        pose = '-' if self.pose is None else '({:6.2f}, {:6.2f}) {:4.0f}°'.format(
            self.pose[0], self.pose[1], math.degrees(self.pose[2]) % 360.0)
        return (f't={self.now():6.1f}  {self.mode:5s} {pose}  v={self.speed:5.2f}  '
                f'랩 {len(self.laps.laps)}  멈춤 {len(self.record.stucks)}')


def main():
    args = parse_args()
    rclpy.init()
    node = SimWatch(args)
    if not node.wait_for_simulator(timeout_s=5.0):
        print(f'/initialpose 구독자가 없다. 시뮬레이터가 떠 있고 ROS_DOMAIN_ID={ROS_DOMAIN_ID} 인지 확인한다.',
              file=sys.stderr)
        rclpy.shutdown()
        return 2
    if not args.no_reset:
        node.reset_to_start()

    last_print = -math.inf
    try:
        while rclpy.ok() and not node.quit and node.now() < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            if args.print_every > 0 and node.now() - last_print >= args.print_every:
                last_print = node.now()
                print(node.status_line(), flush=True)
    except KeyboardInterrupt:
        pass

    node.record.laps = list(node.laps.laps)
    node.record.duration = node.now()
    if node.mode_t is not None:
        node.record.add_mode_time(node.mode, node.now() - node.mode_t)
    print('\n'.join(['', '== sim_watch 요약 =='] + node.record.summary()), flush=True)
    ok = not node.record.stucks and (not args.laps or len(node.record.laps) >= args.laps)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
