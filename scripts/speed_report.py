#!/usr/bin/env python3
"""rosbag 에서 속도·조향 명령과 실제 속도(/odom)를 비교한다. 모터·컨트롤 담당이 쓴다.

    source /opt/ros/humble/setup.bash
    python3 scripts/speed_report.py bags/erpm_1                 # 요약 + 0.5초 표
    python3 scripts/speed_report.py bags/erpm_1 --bin 1.0       # 1초 표
    python3 scripts/speed_report.py bags/erpm_1 --save-npz data/samples/erpm_1/drive.npz   # 테스트 샘플

볼 것 (docs/archive/week13_CONTROL.md 1절)
- odom 부호: + 여야 한다. − 면 AEB 가 꺼진다
- 지연: 명령을 바꾼 뒤 odom 이 따라오는 시간
- 추종 비율: 일정한 명령에서 odom ÷ 명령. 1 에서 멀면 VESC 가 명령 ERPM 을 못 낸다
- 멈춤(stall): 명령은 있는데 바퀴가 안 도는 구간. 그 명령 속도가 min_speed 후보의 하한이다
- /sensors/core 가 있으면(motor, all 프리셋) VESC 가 잰 ERPM 의 부호도 같이 본다
"""
import argparse
import pathlib
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# 빌드하지 않은 노트북에서도 돌도록 레포의 control 패키지를 직접 찾는다
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src' / 'control'))
from control.core.drive_stats import (odom_sign, resample, response_lag, stall_events,  # noqa: E402
                                      tracking_ratio)

CMD_TOPICS = ['/ackermann_cmd', '/drive', '/teleop']  # 앞에 있는 것부터 쓴다. /ackermann_cmd = mux 출력


def read_bag(bag):
    """토픽별 [(기록 시각 s, 메시지)] 를 읽는다. 시각은 bag 안에서 공통이다."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = set(CMD_TOPICS) | {'/odom', '/sensors/core', '/commands/motor/speed'}
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted & set(types))))
    out = {}
    while reader.has_next():
        name, data, stamp = reader.read_next()
        out.setdefault(name, []).append((stamp / 1e9, deserialize_message(data, get_message(types[name]))))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--bin', type=float, default=0.5, help='표 한 줄의 길이 (초)')
    ap.add_argument('--dt', type=float, default=0.02, help='비교용 시간 격자 (초)')
    ap.add_argument('--save-npz', help='명령·odom 시계열을 저장한다 (data/samples 테스트용)')
    args = ap.parse_args()

    msgs = read_bag(pathlib.Path(args.bag).expanduser())
    cmd_topic = next((t for t in CMD_TOPICS if t in msgs), None)
    if cmd_topic is None or '/odom' not in msgs:
        raise SystemExit(f'명령 토픽({CMD_TOPICS}) 또는 /odom 이 없습니다. 있는 토픽: {sorted(msgs)}')
    t0 = min(m[0][0] for m in msgs.values())
    ct = np.array([s for s, _ in msgs[cmd_topic]]) - t0
    cv = np.array([m.drive.speed for _, m in msgs[cmd_topic]])
    cs = np.degrees([m.drive.steering_angle for _, m in msgs[cmd_topic]])
    ot = np.array([s for s, _ in msgs['/odom']]) - t0
    ov = np.array([m.twist.twist.linear.x for _, m in msgs['/odom']])

    grid = np.arange(0.0, max(ct[-1], ot[-1]), args.dt)
    c, o, st = resample(ct, cv, grid), resample(ot, ov, grid), resample(ct, cs, grid)
    sign = odom_sign(c, o)
    o_fixed = o * (sign if sign else 1)
    lag = response_lag(grid, c, o_fixed)
    ratio = tracking_ratio(grid, c, o_fixed, lag)
    stalls = stall_events(grid, c, o)

    print(f'명령 토픽 {cmd_topic} {len(ct)}개 ({len(ct) / (ct[-1] - ct[0]):.0f} Hz), '
          f'/odom {len(ot)}개 ({len(ot) / (ot[-1] - ot[0]):.0f} Hz)')
    print(f'odom 부호: {sign:+d}' + ('   ← 앞으로 가는데 − 다. AEB 가 꺼져 있다 (1-1)' if sign < 0 else ''))
    print(f'지연: {lag:.2f} s   추종 비율(odom/명령, 1초 이상 일정한 구간): '
          + ('일정한 구간이 없다. 사람이 스틱으로 뜬 bag 이면 정상이다. 2-1 의 일정 속도 시험으로 잰다' if np.isnan(ratio) else f'{ratio:.2f}'))
    print(f'odom 이 잰 거리: {np.sum(np.abs(o)) * args.dt:.2f} m')
    if '/sensors/core' in msgs:
        erpm = np.array([m.state.speed for _, m in msgs['/sensors/core']])
        cur = np.array([m.state.current_motor for _, m in msgs['/sensors/core']])
        vin = np.array([m.state.voltage_input for _, m in msgs['/sensors/core']])
        moving = np.abs(erpm) > 300
        print(f'/sensors/core: 움직일 때 ERPM 부호 {np.sign(np.median(erpm[moving])) if moving.any() else 0:+.0f}, '
              f'최대 |ERPM| {np.abs(erpm).max():.0f}, 최대 전류 {np.abs(cur).max():.1f} A, 전압 {vin.min():.1f}~{vin.max():.1f} V')
    if '/commands/motor/speed' in msgs:
        sent = np.array([m.data for _, m in msgs['/commands/motor/speed']])
        print(f'VESC 로 보낸 ERPM 명령: {sent.min():.0f} ~ {sent.max():.0f}')
    print('멈춤(명령 ≥ 0.1 m/s 인데 바퀴가 안 돎, 0.3초 이상):')
    for a, b, v in stalls:
        print(f'  {a:5.1f}~{b:5.1f} s  명령 {v:.2f} m/s  조향 {np.mean(st[(grid >= a) & (grid <= b)]):+.1f}°')
    if not stalls:
        print('  없음')

    print(f'\n  시각    명령 v   odom v   명령 조향')
    for s in np.arange(0.0, grid[-1], args.bin):
        sel = (grid >= s) & (grid < s + args.bin)
        if np.abs(c[sel]).max() > 0.01 or np.abs(o[sel]).max() > 0.02:
            print(f'  {s:5.1f}   {c[sel].mean():+.2f}    {o[sel].mean():+.2f}    {st[sel].mean():+6.1f}°')

    if args.save_npz:
        path = pathlib.Path(args.save_npz)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, cmd=np.column_stack([ct, cv, np.radians(cs)]).astype(np.float32),
                            odom=np.column_stack([ot, ov]).astype(np.float32))
        print(f'\n저장: {path}')


if __name__ == '__main__':
    main()
