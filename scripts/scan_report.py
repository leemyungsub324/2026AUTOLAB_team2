#!/usr/bin/env python3
"""rosbag 의 LiDAR 스캔을 요약한다. TEA 설정이 맞는지, 파이프가 잘 보이는지 확인할 때 쓴다.

    source install/setup.bash
    python3 scripts/scan_report.py bags/lap1                    # 드라이버 원본 /scan
    python3 scripts/scan_report.py bags/lap1 --topic /scan_filtered

볼 것
- 주파수와 빔 수: tea.yaml 의 frequency 와 맞는가 (30 Hz 면 300° 안에 약 834점, 20 Hz 면 약 1250점)
- 유효 각도 범위: -150°~+150° 근처인가. 한쪽이 짧으면 드라이버가 스캔 끝을 자르고 있다 (tea.yaml 의 sample_rate)
- 구간별 유효 비율: 파이프가 보여야 할 방향에서 낮으면 반사 문제이거나 레이저가 파이프 위로 지나간다
- 잡음: 차를 세워 두고 뜬 bag 에서만 본다. 데이터시트 정확도는 ±3 cm 다
"""
import argparse
import pathlib

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

from perception.core.scan_stats import sector_stats, valid_span_deg


def read_scans(bag, topic):
    """bag 에서 (ranges (T, N), angles (N,), 수신 시각 (T,) 초)를 읽는다."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise SystemExit(f'bag에 {topic} 이 없습니다. 있는 토픽: {sorted(types)}')
    ranges, stamps, angles = [], [], None
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        if angles is None:
            angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        if len(msg.ranges) == angles.size:
            ranges.append(msg.ranges)
            stamps.append(stamp * 1e-9)
    if not ranges:
        raise SystemExit(f'{topic} 메시지가 없습니다.')
    return np.asarray(ranges, dtype=float), angles, np.asarray(stamps)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', type=pathlib.Path, help='rosbag 폴더')
    parser.add_argument('--topic', default='/scan')
    parser.add_argument('--sector-deg', type=float, default=30.0, help='구간 폭 (도)')
    parser.add_argument('--range-min', type=float, default=0.05, help='이보다 가까우면 무효 (m)')
    args = parser.parse_args()

    ranges, angles, stamps = read_scans(args.bag, args.topic)
    # 드라이버 원본은 무효 빔이 0.0 이다. 통계에서는 NaN 으로 본다.
    ranges[~np.isfinite(ranges) | (ranges < args.range_min)] = np.nan

    rate = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else float('nan')
    low, high = valid_span_deg(ranges, angles)
    print(f'{args.topic}: 스캔 {len(stamps)}개, {rate:.1f} Hz')
    print(f'빔 {angles.size}개, 간격 {np.degrees(angles[1] - angles[0]):.3f}°, '
          f'메시지 각도 {np.degrees(angles[0]):.1f}° ~ {np.degrees(angles[-1]):.1f}°')
    print(f'유효 각도 범위 {low:.1f}° ~ {high:.1f}°')
    print()
    print('| 구간 (도) | 유효 비율 | 거리 중앙값 (m) | 잡음 (m) |')
    print('| --- | --- | --- | --- |')
    for row in sector_stats(ranges, angles, args.sector_deg):
        print(f"| {row['start_deg']:.0f} ~ {row['end_deg']:.0f} | {row['valid_ratio']:.2f} "
              f"| {row['median_m']:.2f} | {row['noise_m']:.3f} |")


if __name__ == '__main__':
    main()
