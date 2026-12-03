"""한 바퀴 경로로 속도 프로파일을 만들고, 지금 fast.yaml 방식과 랩타임을 비교한다.

  PYTHONNOUSERSITE=1 python3 tools/speed_profile/plan.py ~/2026AUTOLAB_bags/slam/1554_lap1.npz
  PYTHONNOUSERSITE=1 python3 tools/speed_profile/plan.py data/samples/1203_1554/slam_lap1_path.npy --map ~/2026AUTOLAB_bags/slam/1554_lap1.npz

경로: run_slam.sh 결과(npz 의 traj) 또는 (N, 2) npy. 지도(npz 의 grid) 가 있으면 그림 배경으로 그린다.
차선 구간은 profile.yaml 의 baseline.lane_s 로 정하고, 거기서 기준(baseline) 속도를 lane_speed 로 둔다.
랩타임은 "속도표를 그대로 따라갈 때" 값이다. 인지·조향 한계는 들어 있지 않으므로 순위 비교에만 쓴다.
"""
import argparse
import pathlib
import sys

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src' / 'mode_manager'))
from mode_manager.core.speed_profile import ProfileParams, build_profile, lap_time, limit_accel  # noqa: E402

def load_path(path):
    path = pathlib.Path(path).expanduser()
    if path.suffix == '.npz':
        return np.load(path)['traj'][:, 1:3]
    return np.load(path)


def baseline_speed(prof, lane, b, p):
    """지금 fast.yaml: 경로 곡률로 필요한 조향각 → 속도표, 차선 구간은 lane_speed. 가속·감속 한계는 같게 건다.
    실제 반응형 제어는 코너를 보고 나서야 줄이므로 이것보다 늦다 (기준이 실제보다 유리하다)."""
    steer = np.degrees(np.arctan(b['wheelbase'] * np.abs(prof.kappa)))
    v = np.where(steer < b['bands_deg'][0], b['speeds'][0],
                 np.where(steer < b['bands_deg'][1], b['speeds'][1], b['speeds'][2])).astype(float)
    v[lane] = b['lane_speed']
    return limit_accel(v, prof.ds, p['a_acc'], p['a_brake'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path')
    ap.add_argument('--map', help='지도 npz (없고 path 가 npz 면 그것을 쓴다)')
    ap.add_argument('--config', default=str(pathlib.Path(__file__).with_name('profile.yaml')))
    ap.add_argument('-o', '--out', default=None)
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    p, b = cfg['profile'], cfg['baseline']
    xy = load_path(a.path)
    map_npz = a.map or (a.path if a.path.endswith('.npz') else None)

    rows, profiles = [], {}
    for a_lat in cfg['a_lat_list']:
        for v_max in cfg['v_max_list']:
            pp = ProfileParams(ds=p['ds'], smooth_m=p['smooth_m'], v_max=v_max, v_min=p['v_min'],
                               a_lat=a_lat, a_acc=p['a_acc'], a_brake=p['a_brake'])
            prof = build_profile(xy, pp)
            profiles[(a_lat, v_max)] = prof
            rows.append((a_lat, v_max, lap_time(prof), prof.v.mean(), prof.v.min()))
    prof0 = next(iter(profiles.values()))
    s = np.arange(len(prof0.v)) * prof0.ds
    lane = (s >= b['lane_s'][0]) & (s <= b['lane_s'][1])
    v_base = baseline_speed(prof0, lane, b, p)
    t_base = float(np.sum(2 * prof0.ds / (v_base + np.roll(v_base, -1))))

    print(f'한 바퀴 {prof0.length:.1f} m, 차선 구간 {lane.sum() * prof0.ds:.1f} m, '
          f'최대 곡률 {np.abs(prof0.kappa).max():.2f} 1/m (반경 {1 / np.abs(prof0.kappa).max():.2f} m)')
    print(f'기준 (지금 fast.yaml 방식): {t_base:.1f} s/바퀴, 3바퀴 {3 * t_base:.0f} s')
    print('a_lat  v_max   랩타임  3바퀴  기준 대비  평균속도  최저속도')
    for a_lat, v_max, t, vm, vmin in rows:
        print(f'{a_lat:5.1f}  {v_max:5.1f}  {t:6.1f}s  {3 * t:4.0f}s  {100 * (t - t_base) / t_base:+6.0f}%   '
              f'{vm:5.2f}    {vmin:5.2f}')

    fig = plt.figure(figsize=(16, 8))
    ax = fig.add_subplot(1, 2, 1)
    key = (cfg['a_lat_list'][len(cfg['a_lat_list']) // 2], cfg['v_max_list'][len(cfg['v_max_list']) // 2])
    pr = profiles[key]
    if map_npz:
        r = np.load(pathlib.Path(map_npz).expanduser())
        g, res, (ox, oy) = r['grid'], float(r['resolution']), r['origin']
        img = np.full(g.shape, 0.85)
        img[g == 0] = 1.0
        img[g > 50] = 0.0
        ax.imshow(img, cmap='gray', origin='lower', vmin=0, vmax=1,
                  extent=[ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res])
    sc = ax.scatter(pr.xy[:, 0], pr.xy[:, 1], c=pr.v, s=8, cmap='turbo', vmin=0, vmax=max(cfg['v_max_list']))
    ax.plot(*pr.xy[0], 'k*', ms=12)
    fig.colorbar(sc, ax=ax, label='speed cap (m/s)')
    ax.set_title(f'speed profile a_lat={key[0]} v_max={key[1]}  (star = s 0)')
    ax.set_aspect('equal')
    pad = 1.5
    ax.set_xlim(pr.xy[:, 0].min() - pad, pr.xy[:, 0].max() + pad)
    ax.set_ylim(pr.xy[:, 1].min() - pad, pr.xy[:, 1].max() + pad)

    ax = fig.add_subplot(2, 2, 2)
    for (a_lat, v_max), prof in profiles.items():
        if v_max == key[1] or a_lat == key[0]:
            ax.plot(s, prof.v, lw=1, label=f'a_lat {a_lat}, v_max {v_max}: {lap_time(prof):.1f} s')
    ax.plot(s, v_base, 'k--', lw=1.2, label=f'baseline fast.yaml: {t_base:.1f} s')
    ax.fill_between(s, 0, max(cfg['v_max_list']), where=lane, color='y', alpha=0.2, label='lane section (no walls)')
    ax.set_ylabel('m/s')
    ax.legend(fontsize=7, loc='upper right')
    ax.grid(True)
    ax = fig.add_subplot(2, 2, 4)
    ax.plot(s, prof0.kappa)
    ax.set_xlabel('s (m)')
    ax.set_ylabel('curvature (1/m, left +)')
    ax.grid(True)
    fig.tight_layout()
    out = a.out or str(pathlib.Path(a.path).expanduser().with_suffix('')) + '_profile.png'
    fig.savefig(out, dpi=80)
    print(out)


if __name__ == '__main__':
    main()
