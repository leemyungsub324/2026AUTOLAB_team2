#!/usr/bin/env python3
"""풀스택 주행 중 상태를 터미널 한 화면에 0.5초마다 새로 그린다. 차를 띄운 뒤 다른 터미널에서 실행한다.

    cd ~/2026AUTOLAB_team2 && source install/setup.bash
    python3 scripts/live_watch.py                  # 0.5초마다 갱신, 평균속도 구간 5초
    python3 scripts/live_watch.py --window 10      # 최근 10초 평균속도
    python3 scripts/live_watch.py --period 1.0     # 1초마다 갱신

도메인은 스크립트가 직접 2로 정한다. 끝내려면 Ctrl-C.
ros2 topic echo 를 watch 로 여러 개 돌리는 것보다 가볍다 (프로세스 하나, 스캔은 그릴 때만 계산한다).
장애물 판단은 mode_manager 와 같은 함수(core/aeb.py front_distance, valid_ratio)를 쓴다.
"""
import argparse
import collections
import math
import os
import pathlib
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'src' / 'bringup'))
sys.path.insert(0, str(REPO / 'src' / 'mode_manager'))
from bringup.domain import ROS_DOMAIN_ID  # noqa: E402

os.environ['ROS_DOMAIN_ID'] = ROS_DOMAIN_ID  # rclpy.init 전에 정해야 한다

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from ackermann_msgs.msg import AckermannDriveStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

from mode_manager.core.aeb import front_distance, valid_ratio  # noqa: E402

try:
    from msgs.msg import LaneState, LocalPath
except ImportError:  # 빌드 안 한 PC
    LaneState = LocalPath = None
try:
    from vesc_msgs.msg import VescImuStamped, VescStateStamped
except ImportError:  # 개발 PC 에는 vesc 드라이버가 없다
    VescImuStamped = VescStateStamped = None

RED, GREEN, YELLOW, DIM, BOLD, RESET = '\033[31m', '\033[32m', '\033[33m', '\033[2m', '\033[1m', '\033[0m'
CLEAR = '\033[H\033[J'
STALE_S = 1.0  # 이보다 오래 안 온 토픽은 빨간색


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--period', type=float, default=0.5, help='화면 갱신 간격 (s)')
    ap.add_argument('--window', type=float, default=5.0, help='구간 평균속도를 낼 최근 시간 (s)')
    ap.add_argument('--obstacle-dist', type=float, default=1.0,
                    help='정면 통로에 이보다 가까운 점이 있으면 "장애물" (m)')
    ap.add_argument('--half-width', type=float, default=0.2, help='정면 통로 반폭 (m). safe.yaml aeb_clear_half_width')
    ap.add_argument('--aeb-clear', type=float, default=0.6, help='AEB 해제 거리 (m). safe.yaml aeb_clear_dist')
    ap.add_argument('--blind-fov', type=float, default=60.0, help='유효 빔 비율을 볼 정면 시야 (deg). safe.yaml ttc_fov_deg')
    ap.add_argument('--blind-ratio', type=float, default=0.05, help='이 미만이면 lidar blind. safe.yaml min_valid_ratio')
    ap.add_argument('--wheelbase', type=float, default=0.323, help='실측 조향 추정용 (m)')
    ap.add_argument('--cells', type=int, default=3, help='LiPo 셀 수 (docs/hardware.md: 3S)')
    ap.add_argument('--cell-warn', type=float, default=3.6, help='셀당 이 전압 미만이면 노랑 (V)')
    ap.add_argument('--cell-low', type=float, default=3.4, help='셀당 이 전압 미만이면 빨강, 충전할 때 (V)')
    return ap.parse_args()


class SysStats:
    """/proc 에서 CPU·RAM 사용률을 읽는다. 패키지 설치가 필요 없다. 리눅스가 아니면 None."""

    def __init__(self):
        self.prev = self._cpu_times()

    @staticmethod
    def _cpu_times():
        try:
            with open('/proc/stat') as f:
                rows = [ln.split() for ln in f if ln.startswith('cpu')]
        except OSError:
            return None
        # (idle + iowait, 합계). 첫 줄이 전체, 다음이 코어별
        return [(int(r[4]) + int(r[5]), sum(int(x) for x in r[1:8])) for r in rows]

    def read(self):
        """(전체 CPU %, [코어별 %], (사용 MB, 전체 MB)). 앞 호출과의 차이로 CPU 를 낸다."""
        cur = self._cpu_times()
        cpu = cores = None
        if cur and self.prev and len(cur) == len(self.prev):
            pct = [100.0 * (1.0 - (i1 - i0) / max(t1 - t0, 1)) for (i0, t0), (i1, t1) in zip(self.prev, cur)]
            cpu, cores = pct[0], pct[1:]
        self.prev = cur
        mem = None
        try:
            with open('/proc/meminfo') as f:
                info = {ln.split(':')[0]: int(ln.split()[1]) for ln in f}
            total = info['MemTotal'] / 1024
            mem = (total - info['MemAvailable'] / 1024, total)  # Jetson 은 GPU 와 RAM 을 같이 쓴다
        except (OSError, KeyError):
            pass
        return cpu, cores, mem


class Watch(Node):

    def __init__(self, a):
        super().__init__('live_watch')
        self.a = a
        self.last = {}                       # 토픽 → 마지막 수신 시각
        self.count = collections.Counter()   # 토픽 → 이번 화면 사이 수신 수 (Hz 계산)
        self.hz = {}
        self.t_hz = time.monotonic()
        self.autonomy = None
        self.auto_since = None
        self.mode = None
        self.mode_since = None
        self.reason = None                   # mode_manager 의 마지막 경고 ('STOP: aeb' 등)
        self.scan = None
        self.odom_v = self.odom_w = None
        self.speeds = collections.deque()    # (t, v)
        self.dist_total = 0.0
        self.dist_auto = 0.0
        self.t_odom = None
        self.drive = self.cmd = None
        self.imu_wz = None
        self.lane = None
        self.path = {}
        self.dwa = None
        self.vesc = None
        self.sys = SysStats()

        sq = qos_profile_sensor_data
        sub = self.create_subscription
        sub(Bool, '/autonomy', self.on_autonomy, 10)
        sub(String, '/mode', self.on_mode, 10)
        sub(LaserScan, '/scan_filtered', self.on_scan, sq)
        sub(Odometry, '/odom', self.on_odom, sq)
        sub(AckermannDriveStamped, '/drive', lambda m: self.keep('/drive', 'drive', m), 10)
        sub(AckermannDriveStamped, '/ackermann_cmd', lambda m: self.keep('/ackermann_cmd', 'cmd', m), 10)
        sub(String, '/dwa_state', lambda m: self.keep('/dwa_state', 'dwa', m.data), 10)
        sub(Log, '/rosout', self.on_log, 10)
        if LaneState is not None:
            sub(LaneState, '/lane_state', lambda m: self.keep('/lane_state', 'lane', m), 10)
            for t in ('/path_dwa', '/path_gap', '/path_wall'):
                sub(LocalPath, t, lambda m, t=t: self.on_path(t, m), 10)
        if VescImuStamped is not None:
            sub(VescImuStamped, '/sensors/imu', self.on_imu, sq)
            sub(VescStateStamped, '/sensors/core', lambda m: self.keep('/sensors/core', 'vesc', m.state), sq)
        self.create_timer(a.period, self.render)

    # ---------- 수신 ----------
    def mark(self, topic):
        self.last[topic] = time.monotonic()
        self.count[topic] += 1

    def keep(self, topic, attr, value):
        self.mark(topic)
        setattr(self, attr, value)

    def on_autonomy(self, m):
        self.mark('/autonomy')
        if m.data and not self.autonomy:
            self.auto_since, self.dist_auto = time.monotonic(), 0.0
        self.autonomy = m.data

    def on_mode(self, m):
        self.mark('/mode')
        if m.data != self.mode:
            self.mode, self.mode_since = m.data, time.monotonic()

    def on_scan(self, m):
        self.mark('/scan_filtered')
        self.scan = m  # 계산은 그릴 때 한 번만 한다

    def on_odom(self, m):
        self.mark('/odom')
        now = time.monotonic()
        v = m.twist.twist.linear.x
        if self.t_odom is not None:
            d = abs(v) * min(now - self.t_odom, 0.2)  # 끊긴 구간을 거리로 세지 않는다
            self.dist_total += d
            if self.autonomy:
                self.dist_auto += d
        self.t_odom, self.odom_v, self.odom_w = now, v, m.twist.twist.angular.z
        self.speeds.append((now, v))
        while self.speeds and now - self.speeds[0][0] > self.a.window:
            self.speeds.popleft()

    def on_imu(self, m):
        self.mark('/sensors/imu')
        self.imu_wz = m.imu.angular_velocity.z  # deg/s, 왼쪽 + (docs/interfaces.md)

    def on_path(self, topic, m):
        self.mark(topic)
        self.path[topic] = m

    def on_log(self, m):
        if m.name == 'mode_manager' and m.level >= 30:  # WARN 이상
            self.reason = (time.monotonic(), m.msg)

    # ---------- 화면 ----------
    def age(self, topic):
        t = self.last.get(topic)
        return None if t is None else time.monotonic() - t

    def age_txt(self, topic):
        a = self.age(topic)
        if a is None:
            return f'{RED}{"없음":<18}{RESET}'
        hz = self.hz.get(topic, 0.0)
        c = RED if a > STALE_S else DIM
        return f'{c}{f"{hz:4.0f} Hz, {a:4.1f}s 전":<20}{RESET}'

    def render(self):
        a, now = self.a, time.monotonic()
        dt = max(now - self.t_hz, 1e-3)
        self.hz = {k: n / dt for k, n in self.count.items()}
        self.count.clear()
        self.t_hz = now
        L = []

        # 자율주행
        if self.autonomy is None:
            auto = f'{RED}? (/autonomy 없음){RESET}'
        elif self.autonomy:
            auto = f'{GREEN}{BOLD}ON{RESET}  {now - self.auto_since:5.1f}s 째' if self.auto_since else f'{GREEN}{BOLD}ON{RESET}'
        else:
            auto = f'{YELLOW}{BOLD}OFF{RESET} (RB 로 켠다)'
        L.append(f'자율주행   {auto}')

        # 모드
        mc = {'LANE': GREEN, 'WALL': GREEN, 'GAP': GREEN, 'STOP': RED, 'RECOVER': YELLOW}.get(self.mode, RED)
        held = f'  {now - self.mode_since:5.1f}s 유지' if self.mode_since else ''
        L.append(f'/mode      {mc}{BOLD}{self.mode or "?"}{RESET}{held}')
        if self.reason and now - self.reason[0] < 3.0:
            L.append(f'           {RED}{self.reason[1]}{RESET}')

        # 장애물
        L.append('')
        if self.scan is None:
            L.append(f'장애물     {RED}스캔 없음{RESET}')
        else:
            r = np.asarray(self.scan.ranges, dtype=float)
            ang = self.scan.angle_min + np.arange(r.size) * self.scan.angle_increment
            front = front_distance(r, ang, a.half_width)
            ratio = valid_ratio(r, ang, a.blind_fov)
            fwd = np.isfinite(r) & (np.abs(ang) <= math.pi / 2)
            near = (float(r[fwd].min()), math.degrees(float(ang[fwd][np.argmin(r[fwd])]))) if fwd.any() else None
            if front < a.aeb_clear:
                obs = f'{RED}{BOLD}있음 {front:.2f} m (AEB 해제 거리 {a.aeb_clear} m 안){RESET}'
            elif front < a.obstacle_dist:
                obs = f'{YELLOW}{BOLD}있음 {front:.2f} m{RESET}'
            else:
                obs = f'{GREEN}없음{RESET} (정면 {front:.2f} m)' if math.isfinite(front) else f'{GREEN}없음{RESET} (정면 비었음)'
            L.append(f'장애물     {obs}   {DIM}폭 ±{a.half_width} m 통로{RESET}')
            if near:
                L.append(f'최근접     {near[0]:.2f} m @ {near[1]:+.0f}°  {DIM}(전방 ±90°, 왼쪽 +){RESET}')
            bc = RED if ratio < a.blind_ratio else (YELLOW if ratio < 0.5 else '')
            L.append(f'유효 빔    {bc}{ratio * 100:3.0f} %{RESET}  {DIM}정면 {a.blind_fov:.0f}°, {a.blind_ratio * 100:.0f} % 미만이면 lidar blind{RESET}')

        # 속도
        L.append('')
        if self.odom_v is None:
            L.append(f'속도       {RED}/odom 없음{RESET}')
        else:
            vs = [v for _, v in self.speeds]
            avg = sum(vs) / len(vs) if vs else 0.0
            L.append(f'속도       현재 {self.odom_v:+5.2f} m/s   최근 {a.window:.0f}s 평균 {avg:+5.2f}   최고 {max(vs, default=0):+5.2f}')
            if self.auto_since:
                el = now - self.auto_since
                L.append(f'자율 구간  {self.dist_auto:6.1f} m / {el:5.1f} s = 평균 {self.dist_auto / max(el, 1e-3):4.2f} m/s'
                         f'   {DIM}(odom 게인 4200, 줄자와 ±1 % 안){RESET}')
            L.append(f'총 거리    {self.dist_total:6.1f} m')

        # 조향
        L.append('')
        steer = lambda m: f'{math.degrees(m.drive.steering_angle):+5.1f}° {m.drive.speed:+4.2f} m/s' if m else '-'
        L.append(f'명령 /drive          {steer(self.drive)}   {DIM}mode_manager 출력, 왼쪽 +{RESET}')
        L.append(f'실제 /ackermann_cmd  {steer(self.cmd)}   {DIM}mux 출력 (조이스틱 포함){RESET}')
        if self.imu_wz is not None and self.odom_v is not None:
            v = self.odom_v
            est = math.degrees(math.atan(a.wheelbase * math.radians(self.imu_wz) / v)) if abs(v) > 0.3 else None
            est_txt = f'{est:+5.1f}°' if est is not None else '- (0.3 m/s 미만)'
            L.append(f'실측 조향  {est_txt}   {DIM}IMU 회전 {self.imu_wz:+6.1f} deg/s 로 역산{RESET}')

        # 계획·차선
        L.append('')
        if self.lane is not None and self.age('/lane_state') < STALE_S:
            lc = GREEN if self.lane.valid else YELLOW
            L.append(f'차선       {lc}{"OK" if self.lane.valid else "없음"}{RESET} 선 {self.lane.num_lines}개')
        for t, p in sorted(self.path.items()):
            if self.age(t) < STALE_S:
                cl = 'inf' if math.isinf(p.clearance) else f'{p.clearance:.2f} m'
                tgt = f'목표 ({p.x[-1]:.2f}, {p.y[-1]:+.2f})' if p.valid and len(p.x) else '목표 없음'
                L.append(f'{t:<10} {"valid" if p.valid else RED + "invalid" + RESET}  clearance {cl}  {tgt}')
        if self.dwa and self.age('/dwa_state') < STALE_S:
            L.append(f'{DIM}dwa  {self.dwa}{RESET}')

        # 배터리
        L.append('')
        if self.vesc is None or self.age('/sensors/core') > STALE_S:
            L.append(f'배터리     {RED}/sensors/core 없음{RESET}')
        else:
            st = self.vesc
            volt = st.voltage_input
            cell = volt / a.cells
            vc = RED if cell < a.cell_low else (YELLOW if cell < a.cell_warn else GREEN)
            low = f'  {RED}{BOLD}충전할 것{RESET}' if cell < a.cell_low else ''
            fault = getattr(st, 'fault_code', 0)
            fault_txt = f'   {RED}VESC fault {fault}{RESET}' if fault else ''
            L.append(f'배터리     {vc}{volt:5.2f} V{RESET}  셀당 {cell:4.2f} V ({a.cells}S){low}'
                     f'   {DIM}모터 {st.current_motor:+5.1f} A, 입력 {st.current_input:+5.1f} A{RESET}{fault_txt}')

        # 젯슨 자원
        cpu, cores, mem = self.sys.read()
        pc = lambda v: RED if v >= 90 else (YELLOW if v >= 70 else '')  # noqa: E731
        if cpu is not None:
            L.append(f'CPU        {pc(cpu)}{cpu:3.0f} %{RESET}  {DIM}코어 {" ".join(f"{c:3.0f}" for c in cores)}{RESET}')
        if mem is not None:
            used, total = mem
            L.append(f'RAM        {pc(100 * used / total)}{100 * used / total:3.0f} %{RESET}  {DIM}{used / 1024:.1f} / {total / 1024:.1f} GB{RESET}')

        # 토픽 상태
        L.append('')
        L.append(f'{BOLD}토픽{RESET}')
        topics = ['/scan_filtered', '/odom', '/drive', '/ackermann_cmd', '/mode', '/autonomy',
                  '/lane_state', '/path_dwa', '/sensors/imu', '/sensors/core']
        for i in range(0, len(topics), 2):
            L.append('  ' + '   '.join(f'{t:<15}{self.age_txt(t)}' for t in topics[i:i + 2]))

        print(CLEAR + time.strftime('%H:%M:%S') + f'  {DIM}live_watch, Ctrl-C 로 끝{RESET}\n\n' + '\n'.join(L), flush=True)


def main():
    a = parse_args()
    rclpy.init()
    node = Watch(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
