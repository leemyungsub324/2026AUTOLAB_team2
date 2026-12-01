#!/usr/bin/env python3
"""rosbag 으로 차선 감시(mode_manager 의 lane_monitor)를 다시 돌려 임계값을 맞추고 모델을 평가한다.

    export ROS_DOMAIN_ID=2   # bag 만 읽으므로 실제로는 상관없다. 레포 규칙상 함께 적는다
    bash -c 'source install/setup.bash && python3 scripts/lane_monitor_replay.py ~/2026AUTOLAB_bags/1201_2023'
    → ~/2026AUTOLAB_bags/1201_2023/1201_2023.lane_monitor.csv, .png 와 요약 출력

차에서 도는 것과 같은 코드를 bag 순서대로 부른다.
- /scan_int 가 bag 에 있으면 그대로 쓴다. 없으면 /scan_filtered + 영상에서 만든 테이프 점 + /odom 으로
  local_grid core(LocalGrid)를 직접 돌려 만든다. (all 프리셋은 /scan_int, /tape_points, /lane_bev 를 녹화하지 않는다)
- 모델 출력: bag 에 /lane_waypoints_model 이 있으면 그것을, 없거나 --run-model 이면 영상 → BEV → onnxruntime 으로 만든다.
- 판단: mode_manager core 의 ModeManager (force_mode=GAP, monitor_enable=true). 장애물 회피 중 정지(suppressed),
  모델 나이(monitor_max_age_s), 래치 전부 차와 같다. 시각은 bag 에 기록된 받은 시각이다.

LiDAR 가 없는 bag(1124 카메라 bag)은 영상마다 기억만으로 /scan_int 를 만들고, 장애물 판단은 못 하므로 suppressed=false 로 둔다.
onnxruntime 이 필요하다 (pip install onnxruntime). ROS 노드가 아니다.
개발 PC 에서 matplotlib 이 'numpy.core.multiarray failed to import' 로 죽으면 PYTHONNOUSERSITE=1 을 앞에 붙인다.
"""
import argparse
import csv
import dataclasses
import pathlib
import sys

import cv2
import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / 'src' / pkg) for pkg in ('mode_manager', 'perception', 'local_grid', 'bringup')]

from bringup.mount import load_mount, sensor_pose  # noqa: E402
from local_grid.core.grid import LocalGrid, LocalGridParams  # noqa: E402
from mode_manager.core.fsm import Mode, Observation  # noqa: E402
from mode_manager.core.manager import ManagerParams, ModeManager  # noqa: E402
from perception.calib_io import load_model_meta, load_ost  # noqa: E402
from perception.core.camera import bev_maps, scale_intrinsics  # noqa: E402
from perception.core.lane import LaneParams  # noqa: E402
from perception.core.model_io import bev_to_input, output_to_waypoints  # noqa: E402
from perception.core.tape import TapeParams, tape_points  # noqa: E402

CONFIG = REPO / 'src' / 'bringup' / 'config'
SCAN_INT_INC_DEG = 0.24          # /scan_int 각도 간격. /scan_filtered 가 없을 때만 쓴다 (local_grid fallback_angle_inc_deg)
NO_LIDAR_OBS = Observation(obstacle_ahead=False, obstacle_alongside=False, grid_alive=True)


def load_params(profile):
    """safe.yaml 위에 profile.yaml 을 덮어쓴 노드별 파라미터."""
    safe = yaml.safe_load((CONFIG / 'safe.yaml').read_text())
    over = yaml.safe_load((CONFIG / f'{profile}.yaml').read_text()) if profile != 'safe' else {}
    return {node: {**sec['ros__parameters'], **over.get(node, {}).get('ros__parameters', {})}
            for node, sec in safe.items()}


def make(cls, values, **overrides):
    names = {f.name for f in dataclasses.fields(cls)}
    return cls(**{**{k: v for k, v in values.items() if k in names}, **overrides})


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def to_bgr(msg):
    raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'bayer_rggb8':
        return cv2.cvtColor(raw, cv2.COLOR_BayerBG2BGR)   # cv_bridge 와 같은 변환
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
    return raw[..., :3].copy()


def scan_arrays(msg):
    ranges = np.asarray(msg.ranges, dtype=float)
    return ranges, msg.angle_min + np.arange(ranges.size) * msg.angle_increment


class Model:
    """onnxruntime 으로 lane_model 노드와 같은 계산을 한다 (CPU)."""

    def __init__(self, model_dir, max_dist_ratio):
        import onnxruntime   # 모델을 돌릴 때만 필요하다
        self.meta = load_model_meta(model_dir)
        self.session = onnxruntime.InferenceSession(
            str(pathlib.Path(model_dir).expanduser() / 'model.onnx'),
            providers=['CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name
        self.max_dist_ratio = max_dist_ratio

    def __call__(self, bev):
        if [bev.shape[1], bev.shape[0]] != list(self.meta['bev_size']):
            raise SystemExit(f"BEV {bev.shape[1]}x{bev.shape[0]} 가 모델의 {self.meta['bev_size']} 와 다르다")
        output = self.session.run(None, {self.input_name: bev_to_input(bev)})[0]
        return output_to_waypoints(output, self.meta['waypoint_dists_m'], self.meta['norm_m'],
                                   self.max_dist_ratio)


def replay(bag, params, model_dir, run_model, odom_reversed):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    has_int = '/scan_int' in types
    has_lidar = '/scan_filtered' in types
    use_recorded_model = '/lane_waypoints_model' in types and not run_model
    need_image = not use_recorded_model or not has_int

    mp = make(ManagerParams, params['mode_manager'], force_mode=Mode.GAP.value, monitor_enable=True)
    manager = ModeManager(mp)
    laser = sensor_pose(load_mount(CONFIG), 'laser')
    manager.laser_xy = (laser['x'], laser['y'])
    grid = None if has_int else LocalGrid(
        make(LocalGridParams, params['local_grid'], odom_reversed=odom_reversed), manager.laser_xy)
    lane = make(LaneParams, params['lane_detector'])
    tape = make(TapeParams, params['lane_detector'])
    model = None if use_recorded_model else Model(model_dir, params['lane_model']['max_dist_ratio'])
    calib = load_ost(CONFIG / 'ost.yaml')
    maps = None
    print(f'{bag.name}: /scan_int {"녹화됨" if has_int else "local_grid 로 만듦"}, '
          f'LiDAR {"있음" if has_lidar else "없음"}, 모델 {"녹화됨" if use_recorded_model else "다시 돌림"}')

    rows = []
    t0 = None

    def evaluate(t, ranges, angles):
        manager.on_grid(t, ranges, angles)
        obs = manager._obs if has_lidar else NO_LIDAR_OBS
        model_t = manager._model[2] if manager._model is not None else np.nan
        rows.append({
            't_s': round(t - t0, 3),
            'lane_dev_m': manager.lane_dev,
            'capped': int(manager.capped),
            'suppressed': int(obs is None or obs.obstacle_ahead or obs.obstacle_alongside),
            'model_age_s': round(t - model_t, 3) if np.isfinite(model_t) else np.nan,
        })

    while reader.has_next():
        name, raw, stamp = reader.read_next()
        t = stamp * 1e-9
        t0 = t if t0 is None else t0
        if name == '/odom' and grid is not None:
            msg = deserialize_message(raw, get_message(types[name]))
            q, pos = msg.pose.pose.orientation, msg.pose.pose.position
            yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))
            grid.add_odom(stamp_s(msg.header.stamp), (pos.x, pos.y, yaw))
        elif name == '/flir_camera/image_raw' and need_image:
            msg = deserialize_message(raw, get_message(types[name]))
            img = to_bgr(msg)
            if maps is None:
                size = (img.shape[1], img.shape[0])
                K, D, calib_size = calib
                maps = bev_maps(scale_intrinsics(K, calib_size, size), D, size,
                                lane.cam_pitch_deg, lane.cam_height_m, lane.cam_x_m,
                                lane.bev_x_range_m, lane.bev_y_range_m, lane.bev_res_m)
            bev = cv2.remap(img, *maps, cv2.INTER_LINEAR)
            if model is not None:
                xs, ys, valid = model(bev)
                if valid:
                    manager.on_lane_model(xs, ys, t)
            if grid is not None:
                points, ids = tape_points(bev, lane.bev_x_range_m, lane.bev_y_range_m,
                                          lane.bev_res_m, tape)
                grid.add_tape(points, ids, stamp_s(msg.header.stamp), t)
                if not has_lidar:   # LiDAR 없는 bag: 영상마다 기억만으로 /scan_int
                    n = int(round(360.0 / SCAN_INT_INC_DEG))
                    inc = np.radians(SCAN_INT_INC_DEG)
                    ranges = grid.scan(t, None, None, -np.pi, inc, n)
                    evaluate(t, ranges, -np.pi + np.arange(n) * inc)
        elif name == '/lane_waypoints_model' and use_recorded_model:
            msg = deserialize_message(raw, get_message(types[name]))
            if msg.valid:
                manager.on_lane_model(np.asarray(msg.x), np.asarray(msg.y), t)
        elif name == '/scan_filtered':
            msg = deserialize_message(raw, get_message(types[name]))
            ranges, angles = scan_arrays(msg)
            manager.on_scan(ranges, angles, t)    # 장애물 판단(suppressed)
            if grid is not None:
                st = stamp_s(msg.header.stamp)
                grid.add_lidar(ranges, angles, st)
                n = int(round(2.0 * np.pi / msg.angle_increment))
                ranges_int = grid.scan(st, ranges, angles, -np.pi, msg.angle_increment, n)
                evaluate(t, ranges_int, -np.pi + np.arange(n) * msg.angle_increment)
        elif name == '/scan_int':
            msg = deserialize_message(raw, get_message(types[name]))
            evaluate(t, *scan_arrays(msg))
    return rows, mp


def summarize(rows, p):
    dev = np.array([r['lane_dev_m'] for r in rows], dtype=float)
    capped = np.array([r['capped'] for r in rows], dtype=bool)
    ok = np.isfinite(dev)
    events = int(np.sum(capped[1:] & ~capped[:-1]) + (capped[0] if capped.size else 0))
    t = np.array([r['t_s'] for r in rows])
    dt = np.median(np.diff(t)) if t.size > 1 else 0.0
    return {
        'frames': len(rows),
        'valid_ratio': float(ok.mean()) if rows else 0.0,
        'dev_p50_m': float(np.percentile(dev[ok], 50)) if ok.any() else np.nan,
        'dev_p95_m': float(np.percentile(dev[ok], 95)) if ok.any() else np.nan,
        'dev_max_m': float(dev[ok].max()) if ok.any() else np.nan,
        'cap_events': events,
        'capped_s': float(capped.sum() * dt),
        'monitor_dev_m': p.monitor_dev_m,
        'monitor_release_m': p.monitor_release_m,
    }


def plot(rows, p, summary, title, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    blue, ink, ink2, grid_c, cap_c = '#257de0', '#191919', '#666666', '#e6e6e6', '#fbb315'
    t = np.array([r['t_s'] for r in rows])
    dev = np.array([r['lane_dev_m'] for r in rows], dtype=float)
    capped = np.array([r['capped'] for r in rows], dtype=bool)
    fig, (ax, hx) = plt.subplots(1, 2, figsize=(12, 4), gridspec_kw={'width_ratios': [3, 1]},
                                 constrained_layout=True)
    for a in (ax, hx):
        a.set_facecolor('#ffffff')
        a.grid(True, color=grid_c, linewidth=0.8)
        a.set_axisbelow(True)
        for side in ('top', 'right'):
            a.spines[side].set_visible(False)
        for side in ('left', 'bottom'):
            a.spines[side].set_color(ink2)
        a.tick_params(colors=ink2)

    # 상한이 걸린 구간: 배경 띠 (경고색, 제목 문구로도 표시). 글꼴 의존을 없애려고 그림 글자는 영어로 쓴다.
    start = None
    for i, c in enumerate(np.append(capped, False)):
        if c and start is None:
            start = i
        if not c and start is not None:
            ax.axvspan(t[start], t[min(i, len(t) - 1)], color=cap_c, alpha=0.25, linewidth=0)
            start = None
    ax.plot(t, dev, color=blue, linewidth=2.0)
    top = max(np.nanmax(dev) if np.isfinite(dev).any() else 0.0, p.monitor_dev_m) * 1.15
    for y, label in ((p.monitor_dev_m, f'cap {p.monitor_dev_m:.2f} m'),
                     (p.monitor_release_m, f'release {p.monitor_release_m:.2f} m')):
        ax.axhline(y, color=ink2, linewidth=1.0, linestyle='--')
        ax.text(t[-1] if t.size else 0, y, f' {label}', color=ink2, va='bottom', ha='right', fontsize=9)
    ax.set_ylim(0, top)
    ax.set_xlabel('time from bag start (s)', color=ink)
    ax.set_ylabel('lane_dev (m)', color=ink)
    ax.set_title(f'{title}  -  yellow band = speed capped, gaps = no judgement (NaN)',
                 color=ink, fontsize=11, loc='left')

    ok = dev[np.isfinite(dev)]
    if ok.size:
        hx.hist(ok, bins=np.linspace(0, top, 30), color=blue, edgecolor='#ffffff', linewidth=2)
        hx.axvline(summary['dev_p95_m'], color=ink, linewidth=1.5)
        hx.text(summary['dev_p95_m'], hx.get_ylim()[1] * 0.95, f" 95% {summary['dev_p95_m']:.3f} m",
                color=ink, va='top', fontsize=9)
    hx.set_xlabel('lane_dev (m)', color=ink)
    hx.set_ylabel('frames', color=ink)
    hx.set_title(f"valid {summary['valid_ratio'] * 100:.0f}% of frames", color=ink, fontsize=11, loc='left')
    fig.savefig(path, dpi=110, facecolor='#ffffff')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', type=pathlib.Path)
    parser.add_argument('--model-dir', type=pathlib.Path, default=REPO / 'models' / 'current')
    parser.add_argument('--profile', default='safe', help='safe | fast. safe.yaml 위에 덮어쓴다')
    parser.add_argument('--run-model', action='store_true',
                        help='bag 에 /lane_waypoints_model 이 있어도 모델을 다시 돌린다')
    parser.add_argument('--odom-reversed', action='store_true',
                        help='/odom 부호 수정(97ebade) 전 bag (11/24). local_grid.odom_reversed 와 같다')
    parser.add_argument('-o', '--output', type=pathlib.Path,
                        help='출력 경로 앞부분. 기본 <bag>/<이름>.lane_monitor')
    args = parser.parse_args()

    bag = args.bag.expanduser().resolve()
    params = load_params(args.profile)
    rows, p = replay(bag, params, args.model_dir, args.run_model, args.odom_reversed)
    if not rows:
        raise SystemExit('비교할 프레임이 없다 (/scan_filtered, /scan_int, 영상 중 아무것도 없음)')
    out = args.output or bag / f'{bag.name}.lane_monitor'
    with open(f'{out}.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = summarize(rows, p)
    plot(rows, p, summary, bag.name, f'{out}.png')
    print(f'저장: {out}.csv, {out}.png')
    print(f"프레임 {summary['frames']}, 유효 {summary['valid_ratio'] * 100:.1f}%, "
          f"dev 중앙값 {summary['dev_p50_m']:.3f} m, 95% {summary['dev_p95_m']:.3f} m, "
          f"최대 {summary['dev_max_m']:.3f} m, 상한 {summary['cap_events']}번 ({summary['capped_s']:.1f} s)")


if __name__ == '__main__':
    main()
