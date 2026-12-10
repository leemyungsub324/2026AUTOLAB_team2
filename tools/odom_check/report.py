#!/usr/bin/env python3
"""odom 점검: 거리 게인, 원돌이(조향 게인), yaw(회전), 저속 스톨. bag 하나를 읽어 표로 낸다.

먼저 (bash 에서. zsh 면 bash 를 한 번 입력하고 시작):
    cd ~/2026AUTOLAB_team2 && source install/setup.bash

    python3 tools/odom_check/report.py distance bags/dist_1 --actual 5.0      # 줄자 5 m 직진 → 새 ERPM 게인
    python3 tools/odom_check/report.py circle   bags/circle_2                 # 원돌이 구간 목록
    python3 tools/odom_check/report.py circle   bags/circle_2 --diameter 1.42 1.95   # 구간 순서대로 줄자 지름
    python3 tools/odom_check/report.py yaw      bags/1203_1727               # odom yaw 와 자이로가 어디서 다른가
    python3 tools/odom_check/report.py stall    bags/stall_1                 # 명령 속도별 ERPM 흔들림·전류

bag 만 읽는 도구라 ROS_DOMAIN_ID 와 상관없다. 자세한 절차는 docs/archive/week14_CONTROL_old.md.
"""
import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from odom_check import analysis  # noqa: E402

LAG_S = 0.14          # 서보 명령 → 자이로 지연 (tools/bag_viz/export_bag.py GYRO_LAG_S)
STILL = 0.05          # 이보다 느리면 서 있는 것으로 본다 (m/s)


def load(bag):
    from odom_check.bag_io import car_config, read_bag
    bag = pathlib.Path(bag).expanduser()
    data, cfg = read_bag(bag), car_config(bag)
    print(f'bag {bag.name} | config {cfg["config_dir"]}')
    print(f'  ERPM 게인 {cfg["erpm_gain"]:g}, 서보 = {cfg["servo_offset"]} + ({cfg["servo_gain"]}) × δ(rad), '
          f'서보 범위 {cfg["servo_min"]}~{cfg["servo_max"]}, 축간 {cfg["wheelbase"]} m')
    return data, cfg


def cmd_distance(args):
    data, cfg = load(args.bag)
    odom = data['odom']
    found = analysis.runs(odom[:, 0], odom[:, 1], args.move_speed, args.min_s)
    if not found:
        raise SystemExit('움직인 구간이 없습니다. /odom 이 bag 에 있는지, 차가 실제로 달렸는지 보세요.')
    actual = args.actual or []
    if len(actual) == 1:
        actual = actual * len(found)
    print(f'\n{"#":>2} {"시각(s)":>13} {"평균 속도":>8} {"odom 거리":>9} {"줄자":>6} {"odom÷줄자":>9}')
    ratios = []
    for i, (start, end) in enumerate(found):
        m = (odom[:, 0] >= start) & (odom[:, 0] <= end)
        dist = analysis.distance(odom[:, 0], odom[:, 1], start, end)
        line = f'{i + 1:2d} {start:6.1f}~{end:6.1f} {np.mean(np.abs(odom[m, 1])):7.2f}  {dist:8.2f}m'
        if i < len(actual) and actual[i] > 0:
            ratios.append(dist / actual[i])
            line += f' {actual[i]:5.2f}m {ratios[-1]:9.3f}'
        print(line)
    if not ratios:
        print('\n줄자로 잰 거리를 --actual 로 넣으면 새 게인을 계산합니다. (구간마다 다르면 순서대로 여러 개)')
        return
    ratio = float(np.mean(ratios))
    gain = analysis.new_erpm_gain(cfg['erpm_gain'], ratio, 1.0)
    print(f'\n평균 odom÷줄자 = {ratio:.3f} (구간 {len(ratios)}개, 흩어짐 ±{np.std(ratios):.3f})')
    if abs(ratio - 1) < 0.02:
        print('→ 2 % 안이라 그대로 둬도 됩니다.')
    else:
        print(f'→ motor_3300.yaml 의 speed_to_erpm_gain: {gain:.0f}.0 , /vesc_to_odom_node 쪽은 {-gain:.0f}.0')


def cmd_circle(args):
    data, cfg = load(args.bag)
    segs = analysis.circle_segments(data['servo'], data['odom'], data['imu'], cfg, LAG_S,
                                    args.tol, args.min_s, args.settle_s, args.min_speed)
    if not segs:
        raise SystemExit('서보 값이 일정한 원돌이 구간이 없습니다. 같은 조향으로 3초 이상 돌았는지 보세요.')
    print(f'\n{"#":>2} {"시각(s)":>13} {"서보":>6} {"명령 δ":>7} {"속도":>5} {"바퀴":>5} {"odom R":>7} '
          f'{"odom δ":>7}  방향   {"줄자 D":>6} {"실제 δ":>7} {"거리비":>6}')
    diam = args.diameter or []
    points = []
    for i, s in enumerate(segs):
        side = '왼쪽' if s['left'] else '오른쪽'
        line = (f'{i + 1:2d} {s["start"]:6.1f}~{s["end"]:6.1f} {s["servo"]:6.3f} {s["cmd_deg"]:6.1f}° '
                f'{s["speed"]:5.2f} {s["turns"]:5.1f} {s["radius"]:6.2f}m {s["odom_deg"]:6.1f}°  {side:4s}')
        if i < len(diam) and diam[i] > 0:
            true_deg, ratio = analysis.circle_with_tape(s, diam[i], cfg['wheelbase'])
            points.append((s['servo'], true_deg if s['left'] else -true_deg))
            line += f' {diam[i]:5.2f}m {true_deg:6.1f}° {ratio:6.3f}'
        print(line)
    print('\n명령 δ = 지금 게인이 믿는 각도, odom δ = odom 속도로 잰 각도, 실제 δ = 줄자 지름으로 잰 각도.')
    print('바퀴 수가 2 보다 적으면 그 구간은 믿지 않는다. 거리비 = odom 거리 ÷ (바퀴 수 × π × D).')
    if len(points) >= 2:
        gain = analysis.fit_servo_gain([p[0] for p in points], [p[1] for p in points], cfg['servo_offset'])
        print(f'\n줄자 {len(points)}점으로 맞춘 게인: {gain:.3f} (지금 {cfg["servo_gain"]})')
        for value, deg in points:
            print(f'  서보 {value:.3f}: 실제 {deg:+.1f}°, 새 게인으로 {np.degrees((value - cfg["servo_offset"]) / gain):+.1f}°')
    elif not diam:
        print('줄자 지름을 --diameter 로 구간 순서대로 넣으세요. 안 잰 구간은 0.')


def cmd_yaw(args):
    data, cfg = load(args.bag)
    rows, bias = analysis.yaw_breakdown(data['odom'], data['imu'], data['servo'], data['cmd'], cfg,
                                        LAG_S, STILL, args.carry_dps)
    print(f'자이로 바이어스 {bias:.3f} °/s (뺐음), 지연 {LAG_S} s (뺐음)\n')
    print(f'{"상황":<18} {"시간":>6} {"odom yaw":>9} {"자이로":>8} {"odom÷자이로":>10}')
    for name, seconds, odom_deg, gyro_deg in rows:
        ratio = f'{odom_deg / gyro_deg:10.2f}' if abs(gyro_deg) > 20 else ' ' * 10
        print(f'{name:<18} {seconds:5.1f}s {odom_deg:8.0f}° {gyro_deg:7.0f}° {ratio}')
    drive = next(r for r in rows if r[0] == '주행 합계')
    if abs(drive[3]) > 90:
        ratio = drive[2] / drive[3]
        print(f'\n주행 합계 odom÷자이로 = {ratio:.2f} → 대략 맞는 조향 게인 ≈ {cfg["servo_gain"] * ratio:.3f} '
              f'(지금 {cfg["servo_gain"]}). 거리 게인을 고치기 전 odom 속도 기준이라 참고만 한다.')
    print('\n읽는 법')
    print('- 비교는 "주행 합계" 줄로 한다. 0.95~1.05 면 조향 게인이 맞다.')
    print('- "들고 옮김" = 모터 명령 0 인데 자이로가 돈 시간 (사람이 차를 들고 돌림). odom 은 0 이 맞다.')
    print('- "odom 0 인데 회전" = 명령은 있는데 VESC 가 ERPM 0 을 냈다. 저속 스톨이다 (VESC 튜닝 대상).')
    print('- 조향이 큰 줄에서만 비율이 1 에서 멀면 서보 끝(servo_min/max)이나 게인의 끝부분이 틀린 것이다.')


def cmd_stall(args):
    data, cfg = load(args.bag)
    if not len(data['core']) or not len(data['cmd']):
        raise SystemExit('/sensors/core 또는 /commands/motor/speed 가 없습니다. record_bag.sh motor/all/noimage 로 녹화하세요.')
    rows = analysis.stall_table(data['cmd'], data['core'], data['odom'], cfg['erpm_gain'], args.min_s, args.settle_s)
    print(f'\n{"시각(s)":>13} {"명령":>6} {"ERPM 명령":>8} {"측정":>6} {"흔들림":>6} {"전류":>6} {"최대":>6} {"듀티":>5} {"odom÷명령":>8}')
    for r in rows:
        flag = '  ← 스톨 의심' if r['erpm_sd'] > 400 or r['odom_ratio'] < 0.8 else ''
        print(f'{r["start"]:6.1f}~{r["end"]:6.1f} {r["cmd_mps"]:5.2f}  {r["erpm_cmd"]:7.0f} {r["erpm_med"]:6.0f} '
              f'±{r["erpm_sd"]:5.0f} {r["cur_med"]:5.1f}A {r["cur_max"]:5.1f}A {r["duty"]:5.2f} {r["odom_ratio"]:8.2f}{flag}')
    print('\n명령 속도별 요약')
    print(f'{"명령 (m/s)":>11} {"시간":>6} {"흔들림":>7} {"전류":>6} {"최대 전류":>8} {"odom÷명령":>9}')
    for s in analysis.stall_by_speed(rows, [0.0, 0.35, 0.45, 0.55, 0.65, 0.85, 1.2, 9.9]):
        print(f'{s["lo"]:4.2f}~{s["hi"]:4.2f} {s["seconds"]:6.1f}s  ±{s["erpm_sd"]:5.0f} {s["cur_med"]:5.1f}A '
              f'{s["cur_max"]:7.1f}A {s["odom_ratio"]:9.2f}')
    print('\n목표: 흔들림 ±300 이하, 최대 전류 60 A 이하, odom÷명령 0.95~1.05. 넘으면 "← 스톨 의심".')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='what', required=True)

    p = sub.add_parser('distance', help='줄자 직진 → ERPM 게인')
    p.add_argument('bag')
    p.add_argument('--actual', type=float, nargs='+', help='줄자로 잰 거리 (m). 구간 순서대로, 하나면 전부 같은 값')
    p.add_argument('--move-speed', type=float, default=0.1, help='이보다 빠르면 움직이는 중 (m/s)')
    p.add_argument('--min-s', type=float, default=2.0, help='이보다 짧게 움직인 건 버린다 (초)')
    p.set_defaults(func=cmd_distance)

    p = sub.add_parser('circle', help='원돌이 → 반경, 조향각, 조향 게인')
    p.add_argument('bag')
    p.add_argument('--diameter', type=float, nargs='+', help='줄자 지름 (m), 구간 순서대로. 안 잰 구간은 0')
    p.add_argument('--min-s', type=float, default=3.0)
    p.add_argument('--settle-s', type=float, default=1.0)
    p.add_argument('--min-speed', type=float, default=0.2)
    p.add_argument('--tol', type=float, default=0.002)
    p.set_defaults(func=cmd_circle)

    p = sub.add_parser('yaw', help='odom yaw 와 자이로를 상황별로 비교')
    p.add_argument('bag')
    p.add_argument('--carry-dps', type=float, default=20.0, help='서 있는데 이보다 빨리 돌면 사람이 든 것 (°/s)')
    p.set_defaults(func=cmd_yaw)

    p = sub.add_parser('stall', help='명령 속도별 ERPM 흔들림, 전류')
    p.add_argument('bag')
    p.add_argument('--min-s', type=float, default=1.5)
    p.add_argument('--settle-s', type=float, default=0.5)
    p.set_defaults(func=cmd_stall)

    args = ap.parse_args()
    args.func(args)


if __name__ == '__main__':
    main()
