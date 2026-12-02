#!/usr/bin/env python3
"""ROS 없이 시뮬레이터 코어(f110_gym)에 우리 core 함수를 그대로 연결해 덕트 구간을 빠르게 달려 본다.

ROS 시뮬(autolab_sim_launch + stack.launch)은 한 번 확인에 1~2분이 걸린다. 여기서는 같은 맵, 같은 가상 라이다,
같은 파라미터(safe.yaml + sim.yaml)로 몇 초 만에 끝난다. 카메라가 없어서 LANE 은 시험하지 못한다.

    python3 tools/sim_check/run.py                        # 시작점에서 AUTO(WALL/GAP), 덕트 구간을 끝까지
    python3 tools/sim_check/run.py --mode WALL --plot /tmp/wall.png   # 지나간 길을 맵 위에 그린다
    python3 tools/sim_check/run.py --start 5.0 0.0 1.5708 --duration 10

흐름: f110_gym 스캔 → scan_filter(normalize_scan, crop_fov) → wall/gap planner → tracking → ModeManager → 차.
필요: f1sim_ms 설치 (SIM_STACK.md 1-2절). 끝나면 0(덕트 구간 통과) 또는 1(충돌·멈춤·시간 초과).
"""
import argparse
from dataclasses import fields
import math
import pathlib
import sys

import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[2]
for _pkg in ('perception', 'local_planner', 'control', 'mode_manager'):
    sys.path.insert(0, str(REPO / 'src' / _pkg))

from control.core.tracking import PID, TrackParams, track  # noqa: E402
from local_planner.core.gap import GapParams, plan_gap  # noqa: E402
from local_planner.core.wall import WallParams, plan_walls  # noqa: E402
from mode_manager.core.fsm import Mode  # noqa: E402
from mode_manager.core.manager import ManagerParams, ModeManager  # noqa: E402
from perception.core.scan_utils import ScanFilterParams, crop_fov, normalize_scan  # noqa: E402

CONFIG = REPO / 'src' / 'bringup' / 'config'
F1SIM = pathlib.Path.home() / 'f1sim_ms' / 'f1tenth_gym_ros'
MAP = F1SIM / 'maps' / 'autolab_track'
# autolab_sim_launch.py 의 가상 TEA 기본값
SCAN_FOV = 5.236
SCAN_BEAMS = 1250
LIDAR_DIST = 0.27
# 덕트 구간 끝: 왼쪽 통로를 내려와 차선 구간에 들어선 곳 (track.yaml: 왼쪽 덕트 끝 y ≈ -3.0)
DUCT_END_Y = -3.0
DUCT_END_X = (-2.1, -0.6)


def load_params(node, cls, profile):
    """safe.yaml 위에 profile.yaml 을 덮어쓴 값으로 dataclass 를 만든다 (launch 와 같은 순서)."""
    values = yaml.safe_load((CONFIG / 'safe.yaml').read_text())[node]['ros__parameters']
    if profile != 'safe':
        over = yaml.safe_load((CONFIG / f'{profile}.yaml').read_text()) or {}
        values.update(over.get(node, {}).get('ros__parameters', {}))
    return cls(**{f.name: values[f.name] for f in fields(cls)})


def make_env(timestep):
    import gym  # f1sim_ms 가 필요하다. 없으면 여기서 ImportError
    sim = yaml.safe_load((F1SIM / 'config' / 'sim.yaml').read_text())['bridge']['ros__parameters']
    return gym.make('f110_gym:f110-v0', map=str(MAP), map_ext='.png', num_agents=1,
                    timestep=timestep, params={k: float(v) for k, v in sim['vehicle'].items()},
                    num_beams=SCAN_BEAMS, scan_fov=SCAN_FOV, lidar_dist=LIDAR_DIST)


def start_pose():
    start = yaml.safe_load((F1SIM / 'maps' / 'autolab_track.track.yaml').read_text())['start']
    return start['x'], start['y'], start['theta']


class Stack:
    """우리 노드들을 core 함수로 묶은 것. 노드와 같은 순서로 부른다."""

    def __init__(self, mode, profile):
        self.f = load_params('scan_filter', ScanFilterParams, profile)
        self.wall_p = load_params('wall_planner', WallParams, profile)
        self.gap_p = load_params('gap_planner', GapParams, profile)
        self.wall_t = load_params('wall_follow', TrackParams, profile)
        self.gap_t = load_params('gap_follow', TrackParams, profile)
        mp = load_params('mode_manager', ManagerParams, profile)
        self.manager = ModeManager(type(mp)(**{**mp.__dict__, 'force_mode': mode}))
        self.pids = {Mode.WALL: PID(self.wall_t.kp, self.wall_t.ki, self.wall_t.kd, self.wall_t.i_limit),
                     Mode.GAP: PID(self.gap_t.kp, self.gap_t.ki, self.gap_t.kd, self.gap_t.i_limit)}
        self.last_t = None
        self.wall_plan = None

    def step(self, raw_scan, speed, t):
        """스캔 한 장과 odom 속도로 (steer, speed, Output) 를 낸다."""
        inc = SCAN_FOV / SCAN_BEAMS
        ranges, angles = normalize_scan(np.asarray(raw_scan, dtype=float), -SCAN_FOV / 2.0, inc,
                                        math.radians(self.f.yaw_offset_deg), self.f.flip,
                                        self.f.range_min, self.f.range_max)
        ranges, angles = crop_fov(ranges, angles, self.f.fov_deg)
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        m = self.manager
        m.on_odom(speed, t)
        m.on_scan(ranges, angles, t)
        self.wall_plan = plan_walls(ranges, angles, self.wall_p)
        for mode, plan, tp in ((Mode.WALL, self.wall_plan, self.wall_t),
                               (Mode.GAP, plan_gap(ranges, angles, self.gap_p), self.gap_t)):
            steer, cmd = track(*plan, self.pids[mode], dt, tp)
            m.on_command(mode, steer, cmd, t)
        out = m.output(t)
        return out


def run(args):
    timestep = 0.01
    env = make_env(timestep)
    x, y, yaw = args.start if args.start else start_pose()
    obs, _, done, _ = env.reset(np.array([[x, y, yaw]]))
    stack = Stack(args.mode, args.profile)
    steps_per_control = max(1, round(args.control_dt / timestep))
    trace = []          # (t, x, y, yaw, mode, speed_cmd, steer_cmd, v)
    events = []
    steer, speed_cmd = 0.0, 0.0
    stop_since = None
    result = 'timeout'
    t = 0.0
    while t < args.duration:
        v = float(obs['linear_vels_x'][0])
        out = stack.step(obs['scans'][0], v, t)
        steer, speed_cmd = out.steer, out.speed
        px, py, pyaw = (float(obs['poses_x'][0]), float(obs['poses_y'][0]), float(obs['poses_theta'][0]))
        if not trace or trace[-1][4] != out.mode.value:
            events.append(f't={t:5.2f} ({px:5.2f}, {py:5.2f}) {math.degrees(pyaw) % 360:4.0f}° '
                          f'→ {out.mode.value} {out.reason}')
        trace.append((t, px, py, pyaw, out.mode.value, speed_cmd, steer, v))
        for _ in range(steps_per_control):
            obs, _, done, _ = env.step(np.array([[steer, speed_cmd]]))
        t += steps_per_control * timestep
        if obs['collisions'][0]:
            result = 'collision'
            events.append(f't={t:5.2f} ({obs["poses_x"][0]:5.2f}, {obs["poses_y"][0]:5.2f}) 충돌')
            break
        if py < DUCT_END_Y and DUCT_END_X[0] < px < DUCT_END_X[1]:
            result = 'duct_done'
            break
        if out.mode == Mode.STOP and abs(v) < 0.05:
            stop_since = t if stop_since is None else stop_since
            if t - stop_since > args.stuck_s:
                result = 'stuck'
                break
        else:
            stop_since = None
    return result, t, trace, events


def plot(trace, path):
    import cv2
    meta = yaml.safe_load((MAP.parent / (MAP.name + '.yaml')).read_text())
    img = cv2.cvtColor(cv2.imread(str(MAP.parent / meta['image']), cv2.IMREAD_GRAYSCALE), cv2.COLOR_GRAY2BGR)
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    h = img.shape[0]
    colors = {'WALL': (200, 100, 0), 'GAP': (0, 160, 0), 'STOP': (0, 0, 255), 'RECOVER': (0, 140, 255),
              'LANE': (160, 0, 160)}
    scale = 2
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    for (_, x, y, _, mode, *_rest) in trace:
        u, w = int((x - ox) / res * scale), int((h - (y - oy) / res) * scale)
        cv2.circle(img, (u, w), 1, colors.get(mode, (0, 0, 0)), -1)
    cv2.imwrite(str(path), img)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--mode', default='AUTO', choices=['AUTO', 'WALL', 'GAP'])
    ap.add_argument('--profile', default='sim')
    ap.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--control-dt', type=float, default=0.02, help='제어 주기 (s). 실제 스캔은 20~40 Hz')
    ap.add_argument('--stuck-s', type=float, default=10.0, help='STOP 으로 이만큼 서 있으면 끝낸다')
    ap.add_argument('--plot', help='지나간 길을 맵 위에 그린 png 경로')
    args = ap.parse_args()

    result, t, trace, events = run(args)
    print('\n'.join(events))
    modes = {}
    for row in trace:
        modes[row[4]] = modes.get(row[4], 0) + 1
    share = ', '.join(f'{m} {100 * n / len(trace):.0f}%' for m, n in sorted(modes.items()))
    print(f'결과: {result}, {t:.1f} s, 최고 속도 {max(r[7] for r in trace):.2f} m/s, 모드 {share}')
    if args.plot:
        plot(trace, args.plot)
        print(f'그림: {args.plot}')
    return 0 if result == 'duct_done' else 1


if __name__ == '__main__':
    sys.exit(main())
