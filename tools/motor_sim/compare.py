#!/usr/bin/env python3
"""모터(kV)와 기어비별 v_max, a_max, 3바퀴 시간을 표로 낸다. Proposal 의 모터 선택 근거 자료다.

    python3 tools/motor_sim/compare.py                       # tools/motor_sim/vehicle.yaml 사용
    python3 tools/motor_sim/compare.py --config my.yaml

출력은 마크다운 표다. 문서나 발표 자료에 그대로 붙일 수 있다.
"""
import argparse
import pathlib
import sys

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from motor_sim.lap import race_time  # noqa: E402
from motor_sim.limits import a_max, v_max  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent


def compare(config):
    """설정 dict 로 표의 행들을 만든다. 각 행은 (모터, 기어비, v_max, a_max, 시간)."""
    car = config['vehicle']
    rows = []
    for name, motor in config['motors'].items():
        for gear in config['gear_ratios']:
            top = v_max(car['v_bat'], motor['k_e'], gear, car['wheel_radius'])
            accel = a_max(motor['k_t'], car['i_max'], gear, car['mass'], car['wheel_radius'])
            seconds = race_time(
                config['track'], config['laps'], top, accel, car['a_brake'], car['a_lat'])
            rows.append((name, gear, top, accel, seconds))
    return rows


def to_markdown(rows, laps):
    lines = [f'| 모터 | 기어비 | v_max (m/s) | a_max (m/s²) | {laps}바퀴 (s) |',
             '| --- | --- | --- | --- | --- |']
    lines += [f'| {name} | {gear:g} | {top:.1f} | {accel:.1f} | {seconds:.1f} |'
              for name, gear, top, accel, seconds in rows]
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--config', type=pathlib.Path, default=HERE / 'vehicle.yaml')
    args = parser.parse_args()
    with open(args.config) as f:
        config = yaml.safe_load(f)
    try:
        print(to_markdown(compare(config), config['laps']))
    except NotImplementedError as error:
        raise SystemExit(f'아직 구현되지 않은 함수가 있습니다: {error}')


if __name__ == '__main__':
    main()
