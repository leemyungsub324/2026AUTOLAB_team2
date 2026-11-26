"""지도 → 레이스라인 CSV. 오프라인 도구 (레포 루트에서 실행한다).

    export ROS_DOMAIN_ID=2
    source install/setup.bash
    ros2 run planner plan_raceline maps/track1/track1_planner.yaml
    ros2 run planner plan_raceline maps/track1/track1_planner.yaml --start 0 0 0 --out maps/track1/raceline.csv

입력 지도는 planner 전용 맵이다: 매핑한 PNG 에 차선 구간의 테이프 경계를 검은 선으로 그려 넣어 통로를 닫는다.
--start 는 출발 위치와 방향 (map 좌표, rad). Cartographer 맵은 매핑을 시작한 자리가 (0, 0, 0) 이다.
결과: raceline.csv (x, y, s, kappa, v), 같은 이름의 _preview.png (느림 파랑 → 빠름 빨강).
"""
import argparse
import pathlib

import cv2
import numpy as np

from planner.core.centerline import world_to_px
from planner.core.raceline import PlannerParams, plan_track
from planner.map_io import load_map, load_params, save_csv


def preview(free, origin, res, plan, path):
    img = cv2.cvtColor(np.where(free, 255, 60).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    h = free.shape[0]
    to_pt = lambda xy: [(int(c), int(r)) for r, c in world_to_px(xy, origin, res, h)]
    cv2.polylines(img, [np.array(to_pt(plan['center']))], True, (160, 160, 160), 1)
    xy = np.column_stack([plan['x'], plan['y']])
    v = plan['v']
    norm = (v - v.min()) / max(np.ptp(v), 1e-6)
    pts = to_pt(xy)
    for i in range(len(pts)):
        color = (int(255 * (1 - norm[i])), 0, int(255 * norm[i]))
        cv2.line(img, pts[i], pts[(i + 1) % len(pts)], color, 2)
    cv2.circle(img, pts[0], 5, (0, 160, 0), -1)
    cv2.imwrite(str(path), img)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('--start', nargs=3, type=float, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--config', default='src/planner/config/planner.yaml')
    ap.add_argument('--vehicle', default='tools/motor_sim/vehicle.yaml')
    ap.add_argument('--out', help='기본: 지도 폴더의 raceline.csv')
    args = ap.parse_args()

    free, origin, res = load_map(args.map_yaml)
    p = load_params(args.config, args.vehicle, PlannerParams)
    plan = plan_track(free, origin, res, args.start[:2], args.start[2], p)
    out = pathlib.Path(args.out) if args.out else pathlib.Path(args.map_yaml).parent / 'raceline.csv'
    save_csv(out, plan)
    preview(free, origin, res, plan, out.with_name(out.stem + '_preview.png'))
    print(f'저장: {out}  점 {len(plan["x"])}개, 한 바퀴 {plan["length"]:.1f} m, '
          f'예상 {plan["lap_time"]:.1f} s, 속도 {plan["v"].min():.2f}~{plan["v"].max():.2f} m/s, '
          f'통로 반폭 최소 {plan["half_width"].min():.2f} m')
    print(f'곡률 최대 {np.abs(plan["kappa"]).max():.2f} 1/m (상한 {plan["kappa_max"]:.2f})')
    if plan['over_kappa']:
        print(f'경고: {plan["over_kappa"]}개 점이 곡률 상한을 넘는다. 그 코너를 planner 맵에서 깎아 그리거나 '
              'margin 을 줄인다. 미리보기 PNG 에서 위치를 본다')


if __name__ == '__main__':
    main()
