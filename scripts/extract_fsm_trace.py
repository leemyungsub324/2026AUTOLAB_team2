#!/usr/bin/env python3
"""bag → 모드 전환 재생용 시계열 (data/samples/<bag>/fsm_trace.npz). test_fsm_replay.py 가 쓴다.

    source install/setup.bash
    PYTHONNOUSERSITE=1 python3 scripts/extract_fsm_trace.py ~/2026AUTOLAB_bags/1203_2108

/scan_filtered 한 장마다 mode_manager 가 FSM 에 넣는 것을 한 줄로 저장한다.
- observe() 결과 (장애물, 옆 장애물, 왼쪽·오른쪽 벽, 앞쪽 덕트 입구). 파라미터는 지금 safe.yaml
- 그 순간 마지막 /lane_state 의 valid (lane_timeout_s 안에 온 것만)
- 덕트 끝까지 남은 거리: 그 순간 마지막 /dwa_state 의 mem, s 와 bag 의 config/course_cw.yaml legs 로
  course_remaining() 을 계산한다 (/course_remaining 이 생기기 전 bag 이라서)
- 녹화 당시 /mode (비교용)

bag 은 noimage 이상 프리셋이어야 한다 (/scan_filtered, /lane_state, /dwa_state, /mode).
"""
import argparse
import pathlib
import re
import sys

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
for pkg in ('mode_manager', 'local_planner', 'perception'):
    sys.path.insert(0, str(ROOT / 'src' / pkg))
from local_planner.core.course import CourseState, course_from_legs, course_remaining  # noqa: E402
from mode_manager.core.manager import ManagerParams  # noqa: E402
from mode_manager.core.observe import observe  # noqa: E402

TOPICS = ['/scan_filtered', '/lane_state', '/dwa_state', '/mode']
FIELDS = ['t', 'obstacle_ahead', 'obstacle_alongside', 'left_wall', 'right_wall', 'walls_ahead',
          'lane_valid', 'remaining', 'recorded_mode']
MODES = ['LANE', 'WALL', 'GAP', 'STOP', 'RECOVER']


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag', type=pathlib.Path)
    args = ap.parse_args()
    bag = args.bag.expanduser()

    safe = yaml.safe_load((ROOT / 'src/bringup/config/safe.yaml').read_text())
    p = ManagerParams(**safe['mode_manager']['ros__parameters'])
    legs = yaml.safe_load((bag / 'config' / 'course_cw.yaml').read_text())['dwa_planner']['ros__parameters']['legs']
    course = course_from_legs(np.reshape(legs, (-1, 3)).tolist())

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in TOPICS}
    missing = set(TOPICS) - set(types)
    if missing:
        raise SystemExit(f'bag 에 없는 토픽: {sorted(missing)}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))

    lane, lane_t, remaining, mode, rows = False, -np.inf, np.nan, 'WALL', []
    while reader.has_next():
        name, data, t_ns = reader.read_next()
        t, msg = t_ns * 1e-9, deserialize_message(data, types[name])
        if name == '/lane_state':
            lane, lane_t = msg.valid, t
        elif name == '/dwa_state':
            m = re.search(r'mem=(\w+) s=([-\d.]+)', msg.data)
            remaining = course_remaining(CourseState(active=m.group(1) == 'on', s=float(m.group(2))), course)
        elif name == '/mode':
            mode = msg.data
        else:
            ranges = np.asarray(msg.ranges, dtype=float)
            angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
            o = observe(ranges, angles, False, p)
            rows.append([t, o.obstacle_ahead, o.obstacle_alongside, o.left_wall, o.right_wall, o.walls_ahead,
                         lane and t - lane_t <= p.lane_timeout_s, remaining, MODES.index(mode)])

    out = ROOT / 'data' / 'samples' / bag.name / 'fsm_trace.npz'
    out.parent.mkdir(parents=True, exist_ok=True)
    arr = np.array(rows, dtype=float)
    np.savez_compressed(out, **{f: arr[:, i] for i, f in enumerate(FIELDS)}, modes=np.array(MODES))
    print(f'{out}: 스캔 {len(rows)}장, {arr[-1, 0] - arr[0, 0]:.1f} s')


if __name__ == '__main__':
    main()
