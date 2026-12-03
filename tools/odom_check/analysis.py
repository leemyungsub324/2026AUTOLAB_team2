"""odom 점검 계산. numpy 만 쓴다 (ROS 없음). report.py 가 bag 을 읽어 여기로 넘긴다.

배열 모양은 bag_io.read_bag() 과 같다.
    odom (N, 3) t, linear.x, angular.z      imu (N, 2) t, 자이로 z (deg/s)
    servo (N, 2) t, 서보 값                  core (N, 4) t, ERPM, 전류, 듀티      cmd (N, 2) t, ERPM 명령
"""
import numpy as np


def _dt(t):
    return np.diff(t, prepend=t[0])


def gyro_on_odom(odom, imu, lag_s, still_speed):
    """odom 시각에 맞춘 자이로 (rad/s). 지연을 빼고, 서 있을 때의 평균(바이어스)을 뺀다.

    Returns: (자이로 rad/s 배열, 바이어스 deg/s)
    """
    t, v = odom[:, 0], odom[:, 1]
    g = np.interp(t, imu[:, 0] - lag_s, imu[:, 1])
    still = np.abs(v) < still_speed
    bias = float(np.median(g[still])) if still.sum() > 20 else 0.0
    return np.radians(g - bias), bias


def runs(t, v, move_speed, min_s):
    """차가 움직인 구간 [(시작, 끝)]. |v| 가 move_speed 이상인 시간이 min_s 이상인 것만."""
    moving = np.abs(v) >= move_speed
    out, start = [], None
    for i, m in enumerate(moving):
        if m and start is None:
            start = i
        if (not m or i == len(moving) - 1) and start is not None:
            end = i if m else i - 1
            if t[end] - t[start] >= min_s:
                out.append((float(t[start]), float(t[end])))
            start = None
    return out


def distance(t, v, start, end, pad_s=1.0):
    """start~end 앞뒤로 pad_s 를 더한 구간에서 odom 이 잰 거리 (m). 출발·정지 가속 부분도 들어간다."""
    m = (t >= start - pad_s) & (t <= end + pad_s)
    return float(np.sum(np.abs(v[m]) * _dt(t)[m]))


def new_erpm_gain(old_gain, odom_m, actual_m):
    """odom 거리 ÷ 줄자 거리 비율로 speed_to_erpm_gain 을 고친다.

    odom 속도 = ERPM ÷ 게인 이므로, odom 이 길게 쟀으면(비율 > 1) 게인을 그만큼 키운다.
    """
    return old_gain * odom_m / actual_m


def steer_from_servo(servo_value, gain, offset):
    """서보 값 → 조향각 (rad). vesc_to_odom 과 같은 식."""
    return (np.asarray(servo_value) - offset) / gain


def yaw_breakdown(odom, imu, servo, cmd, cfg, lag_s, still_speed, carry_dps):
    """누적 회전(도)을 상황별로 나눈다. odom yaw 와 자이로가 어디서 갈라지는지 본다.

    상황
    - 주행: |v| ≥ still_speed. 조향 명령 크기(5, 15, 22°)와 좌우로 더 나눈다
    - 들고 옮김: 서 있는데(odom 0) 모터 명령도 거의 0 이고, 자이로가 carry_dps 를 넘는 순간이 있는 정지 구간
    - odom 0 인데 회전: 모터 명령은 있는데 odom 은 0 이고 자이로는 돈 구간 (ERPM 을 못 잰 스톨)
    - 정지: 나머지 서 있는 시간 (자이로 바이어스가 맞으면 0 근처)
    Returns: [(이름, 시간 s, odom 도, 자이로 도)], 바이어스 deg/s
    """
    t, v, w_odom = odom[:, 0], odom[:, 1], odom[:, 2]
    w_gyro, bias = gyro_on_odom(odom, imu, lag_s, still_speed)
    dt = _dt(t)
    delta = np.degrees(steer_from_servo(np.interp(t, servo[:, 0], servo[:, 1]),
                                        cfg['servo_gain'], cfg['servo_offset']))
    cmd_now = np.interp(t, cmd[:, 0], cmd[:, 1]) if len(cmd) else np.zeros_like(t)

    moving = np.abs(v) >= still_speed
    carried = np.zeros_like(moving)
    missed = np.zeros_like(moving)
    # 정지 구간마다: 그 안에서 자이로가 크게 돌았으면 통째로 '들고 옮김' 또는 'odom 0 인데 회전'
    for start, end in runs(t, (~moving).astype(float), 0.5, 0.0):
        m = (t >= start) & (t <= end)
        if not np.any(np.abs(np.degrees(w_gyro[m])) > carry_dps):
            continue
        if np.median(np.abs(cmd_now[m])) < 1.0:
            carried |= m
        else:
            missed |= m
    stopped = ~moving & ~carried & ~missed

    def row(name, m):
        return (name, float(dt[m].sum()), float(np.degrees(np.sum(w_odom[m] * dt[m]))),
                float(np.degrees(np.sum(w_gyro[m] * dt[m]))))

    rows = [row('전체', np.ones_like(moving)), row('주행 합계', moving),
            row('  후진', moving & (v < 0))]
    for lo, hi in ((0, 5), (5, 15), (15, 22), (22, 90)):
        for side, sm in (('왼쪽', delta > 0), ('오른쪽', delta <= 0)):
            m = moving & (v > 0) & sm & (np.abs(delta) >= lo) & (np.abs(delta) < hi)
            if dt[m].sum() >= 0.5:
                rows.append(row(f'  전진 {side} {lo}~{hi}°', m))
    rows += [row('들고 옮김', carried), row('odom 0 인데 회전', missed), row('정지', stopped)]
    return rows, bias


def circle_segments(servo, odom, imu, cfg, lag_s, tol, min_s, settle_s, min_speed, min_turns=0.5):
    """서보 값이 min_s 초 이상 그대로이고 min_turns 바퀴 이상 돈 원돌이 구간마다 반경과 조향각.

    Returns: [dict(start, end, servo, cmd_deg, speed, turns, odom_m, radius, odom_deg)]
        radius = odom 속도 ÷ 자이로. odom 속도가 틀리면 radius 도 같은 비율로 틀린다.
        그래서 줄자 지름이 있으면 circle_with_tape() 로 다시 본다.
    """
    out, start = [], 0
    imu_t = imu[:, 0] - lag_s
    v_imu = np.interp(imu_t, odom[:, 0], odom[:, 1])
    still = np.abs(v_imu) < 0.005
    bias = float(np.median(imu[still, 1])) if still.sum() > 20 else 0.0
    wz = np.radians(imu[:, 1] - bias)
    for i in range(1, len(servo) + 1):
        if i < len(servo) and abs(servo[i, 1] - servo[start, 1]) <= tol:
            continue
        t0, t1 = servo[start, 0], servo[i - 1, 0]
        value = float(np.median(servo[start:i, 1]))
        start = i
        if t1 - t0 < min_s:
            continue
        m = (imu_t > t0 + settle_s) & (imu_t < t1) & (v_imu > min_speed)
        if m.sum() < 10:
            continue
        v, w = v_imu[m], wz[m]
        radius = float(np.median(v / np.maximum(np.abs(w), 1e-3)))
        dt = _dt(imu_t[m])
        if abs(np.sum(w * dt)) / (2 * np.pi) < min_turns:
            continue
        out.append({
            'start': float(t0), 'end': float(t1), 'servo': value,
            'cmd_deg': float(np.degrees(steer_from_servo(value, cfg['servo_gain'], cfg['servo_offset']))),
            'speed': float(np.median(v)),
            'turns': float(abs(np.sum(w * dt)) / (2 * np.pi)),
            'odom_m': float(np.sum(v * dt)),
            'radius': radius,
            'odom_deg': float(np.degrees(np.arctan(cfg['wheelbase'] / radius))),
            'left': bool(np.median(w) > 0),
        })
    return out


def circle_with_tape(segment, diameter_m, wheelbase):
    """줄자로 잰 지름(뒷바퀴 축 가운데가 그린 원)으로 실제 조향각과 odom 거리 비율.

    자이로 바퀴 수는 믿을 수 있다(적분 오차 1% 안). 그래서 실제 거리 = 바퀴 수 × π × D.
    Returns: (실제 조향각 도, odom 거리 ÷ 실제 거리)
    """
    true_deg = float(np.degrees(np.arctan(wheelbase / (diameter_m / 2))))
    true_m = segment['turns'] * np.pi * diameter_m
    return true_deg, segment['odom_m'] / true_m


def fit_servo_gain(servo_values, true_deg, offset):
    """(서보 값, 실제 조향각) 점들로 게인 하나를 맞춘다. 오프셋은 고정, 원점(오프셋)을 지나는 직선.

    서보 − 오프셋 = 게인 × δ(rad) 의 최소제곱.
    """
    x = np.radians(np.asarray(true_deg, dtype=float))
    y = np.asarray(servo_values, dtype=float) - offset
    return float(np.sum(x * y) / np.sum(x * x))


def stall_table(cmd, core, odom, erpm_gain, min_s, settle_s, min_cmd_mps=0.1):
    """ERPM 명령이 min_s 초 이상 같은 구간마다 모터 상태. min_cmd_mps 보다 작은 명령은 뺀다.

    Returns: [dict(start, end, cmd_mps, erpm_med, erpm_sd, cur_med, cur_max, duty, odom_ratio)]
        erpm_sd 가 크면 모터가 툭툭 끊기며 돈다 (센서리스가 위치를 놓침).
        odom_ratio = odom 속도 ÷ 명령 속도. 1 에서 멀면 VESC 가 명령을 못 낸다.
    """
    out, start = [], 0
    for i in range(1, len(cmd) + 1):
        if i < len(cmd) and abs(cmd[i, 1] - cmd[start, 1]) < 1.0:
            continue
        t0, t1, value = cmd[start, 0], cmd[i - 1, 0], float(cmd[start, 1])
        start = i
        if t1 - t0 < min_s or abs(value) < min_cmd_mps * abs(erpm_gain):
            continue
        mc = (core[:, 0] > t0 + settle_s) & (core[:, 0] <= t1)
        mo = (odom[:, 0] > t0 + settle_s) & (odom[:, 0] <= t1)
        if mc.sum() < 5 or mo.sum() < 5:
            continue
        erpm, cur = np.abs(core[mc, 1]), np.abs(core[mc, 2])
        out.append({
            'start': float(t0), 'end': float(t1), 'cmd_mps': value / erpm_gain,
            'erpm_cmd': abs(value), 'erpm_med': float(np.median(erpm)), 'erpm_sd': float(np.std(erpm)),
            'cur_med': float(np.median(cur)), 'cur_max': float(np.max(cur)),
            'duty': float(np.median(np.abs(core[mc, 3]))),
            'odom_ratio': float(np.median(odom[mo, 1]) / (value / erpm_gain)),
        })
    return out


def stall_by_speed(rows, edges):
    """stall_table 행들을 명령 속도 구간별로 묶는다 (시간 가중 평균, 최대 전류는 최댓값)."""
    out = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = [r for r in rows if lo <= abs(r['cmd_mps']) < hi]
        if not sel:
            continue
        w = np.array([r['end'] - r['start'] for r in sel])
        avg = lambda k: float(np.sum(w * [r[k] for r in sel]) / w.sum())  # noqa: E731
        out.append({'lo': lo, 'hi': hi, 'seconds': float(w.sum()), 'n': len(sel),
                    'erpm_sd': avg('erpm_sd'), 'cur_med': avg('cur_med'),
                    'cur_max': max(r['cur_max'] for r in sel), 'odom_ratio': avg('odom_ratio')})
    return out
