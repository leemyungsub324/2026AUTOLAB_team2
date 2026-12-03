"""bag → numpy 배열. 이 폴더에서 ROS(rosbag2_py)를 쓰는 곳은 여기 하나다.

개발 PC 에는 vesc_msgs 가 없어서 VESC 메시지(/sensors/core, /sensors/imu)는 CDR 을 직접 읽는다.
(tools/bag_viz/export_bag.py 의 vesc_header() 와 같은 방법)
"""
import pathlib
import struct

import numpy as np
import yaml

# VescState 의 float64 순서: temp_fet, temp_motor, current_motor, current_input, avg_id, avg_iq,
# duty_cycle, speed(ERPM), ...
_CORE_CURRENT, _CORE_DUTY, _CORE_ERPM = 2, 6, 7
_IMU_GYRO_Z = 8   # VescImu: ypr(3), linear_acceleration(3), angular_velocity(3) → z 는 8번. 단위 deg/s


def vesc_header(data):
    """VESC 메시지 CDR 에서 header 다음 float64 가 시작하는 위치."""
    length = struct.unpack_from('<I', data, 12)[0]
    end = 16 + length
    return 4 + ((end - 4 + 7) // 8) * 8


def read_bag(bag):
    """bag 폴더 → dict. 시각은 bag 첫 메시지 기준 초. 없는 토픽은 빈 배열.

    servo  (N, 2) t, 실제로 보낸 서보 값 (/sensors/servo_position_command)
    odom   (N, 3) t, linear.x (m/s), angular.z (rad/s)
    imu    (N, 2) t, 자이로 z (deg/s, 왼쪽 +)
    core   (N, 4) t, 측정 ERPM, 모터 전류 (A), 듀티
    cmd    (N, 2) t, 보낸 ERPM 명령 (/commands/motor/speed)
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {'/sensors/servo_position_command', '/odom', '/sensors/imu', '/sensors/core',
              '/commands/motor/speed'}
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted & set(types))))
    rows = {k: [] for k in ('servo', 'odom', 'imu', 'core', 'cmd')}
    while reader.has_next():
        name, raw, stamp = reader.read_next()
        t = stamp * 1e-9
        if name == '/sensors/imu':
            rows['imu'].append((t, struct.unpack_from('<16d', raw, vesc_header(raw))[_IMU_GYRO_Z]))
        elif name == '/sensors/core':
            v = struct.unpack_from('<8d', raw, vesc_header(raw))
            rows['core'].append((t, v[_CORE_ERPM], v[_CORE_CURRENT], v[_CORE_DUTY]))
        elif name == '/odom':
            m = deserialize_message(raw, get_message(types[name]))
            rows['odom'].append((t, m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif name == '/sensors/servo_position_command':
            rows['servo'].append((t, deserialize_message(raw, get_message(types[name])).data))
        elif name == '/commands/motor/speed':
            rows['cmd'].append((t, deserialize_message(raw, get_message(types[name])).data))
    width = {'servo': 2, 'odom': 3, 'imu': 2, 'core': 4, 'cmd': 2}
    out = {k: np.array(v, dtype=float).reshape(-1, width[k]) for k, v in rows.items()}
    t0 = min(a[0, 0] for a in out.values() if len(a))
    for a in out.values():
        if len(a):
            a[:, 0] -= t0
    return out


def car_config(bag):
    """bag 의 config/ (녹화 당시 yaml) 에서 게인을 읽는다. 없으면 레포의 지금 값."""
    config = pathlib.Path(bag) / 'config'
    if not config.is_dir():
        config = pathlib.Path(__file__).resolve().parents[2] / 'src' / 'bringup' / 'config'
    vesc = yaml.safe_load((config / 'vesc.yaml').read_text())
    motor = yaml.safe_load((config / 'motor_3300.yaml').read_text())['/**']['ros__parameters']
    return {
        'wheelbase': vesc['vesc_to_odom_node']['ros__parameters']['wheelbase'],
        'servo_min': vesc['/**']['ros__parameters']['servo_min'],
        'servo_max': vesc['/**']['ros__parameters']['servo_max'],
        'erpm_gain': motor['speed_to_erpm_gain'],
        'servo_gain': motor['steering_angle_to_servo_gain'],
        'servo_offset': motor['steering_angle_to_servo_offset'],
        'config_dir': str(config),
    }
