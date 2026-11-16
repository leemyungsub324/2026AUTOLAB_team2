"""점질량 랩타임 계산. 구간 목록으로 된 트랙을 가속·제동·코너 한계 안에서 가장 빨리 달린다. (총괄)

f1tenth_gym 의 dynamic_models.py 를 돌리기 전에 "최고 속도와 가속 중 무엇이 랩타임을 좌우하는가"를
빠르게 비교하려는 도구다. 조향 지연, 타이어 모델, 장애물 회피는 들어 있지 않다.
"""
import numpy as np


def speed_limits(segments, v_top, a_lat, step):
    """트랙을 step 간격으로 잘라 지점마다의 속도 상한을 만든다.

    Args:
        segments: 구간 목록. 각 구간은 dict 이다.
            {'length': 3.0}                        직선 (m)
            {'radius': 0.8, 'angle_deg': 90}       코너. 길이는 반지름 × 각도
            어느 쪽이든 'v_limit' 을 넣으면 그 구간의 속도 상한이 된다 (차선·장애물 구간).
        v_top: 최고 속도 (m/s)
        a_lat: 코너에서 쓸 수 있는 횡가속도 (m/s²). 코너 속도 = sqrt(a_lat × 반지름)
        step: 계산 간격 (m)

    Returns:
        (N,) 배열: 지점마다의 속도 상한 (m/s)
    """
    limits = []
    for segment in segments:
        limit = min(v_top, segment.get('v_limit', np.inf))
        if 'radius' in segment:
            length = segment['radius'] * np.radians(segment['angle_deg'])
            limit = min(limit, np.sqrt(a_lat * segment['radius']))
        else:
            length = segment['length']
        limits += [limit] * max(1, int(round(length / step)))
    return np.array(limits)


def speed_profile(limits, a_accel, a_brake, step, v_start=0.0):
    """속도 상한 안에서 가속·제동 한계를 지키는 가장 빠른 속도 분포.

    앞에서 뒤로 한 번(가속 한계), 뒤에서 앞으로 한 번(제동 한계) 훑는다.
    """
    speed = np.minimum(limits, np.inf)
    speed[0] = min(speed[0], v_start)
    for i in range(1, len(speed)):
        speed[i] = min(speed[i], np.sqrt(speed[i - 1] ** 2 + 2.0 * a_accel * step))
    for i in range(len(speed) - 2, -1, -1):
        speed[i] = min(speed[i], np.sqrt(speed[i + 1] ** 2 + 2.0 * a_brake * step))
    return speed


def race_time(segments, laps, v_top, a_accel, a_brake, a_lat, step=0.01):
    """정지 상태에서 출발해 laps 바퀴를 도는 시간 (s)."""
    limits = np.tile(speed_limits(segments, v_top, a_lat, step), laps)
    speed = speed_profile(limits, a_accel, a_brake, step)
    average = (speed[:-1] + speed[1:]) / 2.0
    # 출발 직후 첫 칸은 평균 속도로 나눠야 0으로 나누지 않는다. 마지막 칸은 끝 속도로 지난다.
    return float(np.sum(step / average) + step / speed[-1])
