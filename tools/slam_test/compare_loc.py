"""측위 결과(run_loc.sh) 를 기준 궤적(같은 bag 을 통째로 매핑한 run_slam.sh 결과)과 시각별로 비교한다.

  PYTHONNOUSERSITE=1 python3 tools/slam_test/compare_loc.py <loc.npz> <기준 slam.npz>
두 지도 좌표계는 같은 bag 시작점에서 출발했으므로 거의 같다고 본다 (그래서 같은 bag 을 나눈 경우에만 의미가 있다).
"""
import pathlib
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    loc_path, ref_path = (pathlib.Path(p).expanduser() for p in sys.argv[1:3])
    loc, ref = np.load(loc_path), np.load(ref_path)
    lt, rt = loc['traj'], ref['traj']
    t = lt[:, 0]
    ok = (t >= rt[0, 0]) & (t <= rt[-1, 0])
    t = t[ok]
    rx, ry = np.interp(t, rt[:, 0], rt[:, 1]), np.interp(t, rt[:, 0], rt[:, 2])
    ryaw = np.interp(t, rt[:, 0], np.unwrap(rt[:, 3]))
    ex, ey = lt[ok, 1] - rx, lt[ok, 2] - ry
    err = np.hypot(ex, ey)
    eyaw = np.degrees((lt[ok, 3] - ryaw + np.pi) % (2 * np.pi) - np.pi)
    # 진행 방향 오차(앞뒤)와 옆 오차로 나눈다. 속도 계획에는 앞뒤 오차가, 조향에는 옆 오차가 중요하다
    along = ex * np.cos(ryaw) + ey * np.sin(ryaw)
    across = -ex * np.sin(ryaw) + ey * np.cos(ryaw)
    stats = (f'pos err median {np.median(err):.2f} m, p95 {np.percentile(err, 95):.2f} m, max {err.max():.2f} m | '
             f'along p95 {np.percentile(np.abs(along), 95):.2f} m, across p95 {np.percentile(np.abs(across), 95):.2f} m | '
             f'yaw p95 {np.percentile(np.abs(eyaw), 95):.1f} deg')
    print(loc_path.name, stats)

    fig, axes = plt.subplots(1, 2, figsize=(16, 7))
    ax = axes[0]
    if 'grid' in loc:
        g, res, (ox, oy) = loc['grid'], float(loc['resolution']), loc['origin']
        img = np.full(g.shape, 0.85)
        img[g == 0] = 1.0
        img[g > 50] = 0.0
        ax.imshow(img, cmap='gray', origin='lower', vmin=0, vmax=1,
                  extent=[ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res])
    ax.plot(rx, ry, 'b-', lw=1, label='reference (full-bag SLAM)')
    sc = ax.scatter(lt[ok, 1], lt[ok, 2], c=err, s=3, cmap='autumn_r', vmin=0, vmax=0.5, label='localization')
    fig.colorbar(sc, ax=ax, label='position error (m)')
    ax.set_aspect('equal')
    ax.legend(loc='upper right')
    ax.set_title(loc_path.stem)
    ax = axes[1]
    ax.plot(t - t[0], along, label='along-track error (m)')
    ax.plot(t - t[0], across, label='cross-track error (m)')
    ax.plot(t - t[0], eyaw / 10, label='yaw error (deg / 10)')
    ax.grid(True)
    ax.legend()
    ax.set_xlabel('time (s)')
    ax.set_title(stats.replace(' | ', '\n'), fontsize=9)
    fig.tight_layout()
    out = loc_path.with_suffix('.png')
    fig.savefig(out, dpi=80)
    print(out)


if __name__ == '__main__':
    main()
