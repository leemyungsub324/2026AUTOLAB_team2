"""run_slam.sh 결과(npz) → 지도 + 궤적 그림(png), 그리고 SLAM 보정량 요약.

  PYTHONNOUSERSITE=1 python3 tools/slam_test/plot_result.py ~/2026AUTOLAB_bags/slam/1203_1554_slam.npz
"""
import pathlib
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    path = pathlib.Path(sys.argv[1]).expanduser()
    r = np.load(path)
    traj = r['traj']
    fig, axes = plt.subplots(1, 2, figsize=(16, 8))
    ax = axes[0]
    if 'grid' in r:
        g, res, (ox, oy) = r['grid'], float(r['resolution']), r['origin']
        img = np.full(g.shape, 0.85)
        img[g == 0] = 1.0
        img[g > 50] = 0.0
        ax.imshow(img, cmap='gray', origin='lower', vmin=0, vmax=1,
                  extent=[ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res])
    if len(traj):
        ax.plot(traj[:, 1], traj[:, 2], 'r-', lw=0.8, label='SLAM (map → base_link)')
        ax.plot(traj[0, 1], traj[0, 2], 'go')
        ax.legend(loc='upper right')
    ax.set_title(f'{path.stem}: map + SLAM trajectory')
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    if len(traj):
        ax.plot(traj[:, 4], traj[:, 5], 'b-', lw=0.8, label='odom v + gyro (dead reckoning)')
        ax.plot(traj[:, 1], traj[:, 2], 'r-', lw=0.8, label='SLAM')
        ax.legend(loc='upper right')
        corr = np.hypot(traj[:, 1] - traj[:, 4], traj[:, 2] - traj[:, 5])
        dyaw = np.degrees((traj[:, 3] - traj[:, 6] + np.pi) % (2 * np.pi) - np.pi)
        txt = (f'scan matching correction at end: {corr[-1]:.2f} m, {dyaw[-1]:.1f} deg\n'
               f'max correction: {corr.max():.2f} m')
        ax.set_title(txt)
        print(path.name, txt.replace('\n', ' | '))
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    out = path.with_suffix('.png')
    fig.savefig(out, dpi=80)
    print(out)


if __name__ == '__main__':
    main()
