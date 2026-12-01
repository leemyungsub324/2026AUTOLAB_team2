"""/odom 속도 부호가 어디서 뒤집히는지 판정한다. rclpy import 금지.

세 값의 부호를 함께 본다 (바퀴를 띄우고 앞으로 명령할 때).
  ① /commands/motor/speed : ackermann_to_vesc 가 VESC 로 보낸 ERPM
  ② /sensors/core state.speed : VESC 가 잰 ERPM
  ③ /odom twist.twist.linear.x : vesc_to_odom 이 계산한 속도
"""
import numpy as np

from control.core.drive_stats import resample

UNKNOWN = -1
CASES = {
    0: '정상: 보낸 ERPM, VESC 보고, odom 이 모두 + 다',
    1: '드라이버(vesc_to_odom)가 부호를 뒤집는다 → vesc_to_odom_node 게인 부호로 상쇄 (motor_*.yaml)',
    2: 'VESC 가 명령과 반대 부호로 보고한다 → VESC Tool 모터 방향 설정 확인',
    3: '게인이 음수이고 모터 방향을 반대로 맞춰 뒀다 → 게인을 + 로, VESC 모터 방향도 함께 바꾼다',
    UNKNOWN: '판정 불가: 앞으로 명령하는 구간이 없거나 바퀴가 돌지 않았다',
}


def classify_sign_case(cmd_erpm, vesc_erpm, odom_v):
    """앞으로 명령하는 동안의 대표값 세 개로 경우 번호를 고른다.

    Args:
        cmd_erpm: ① 보낸 ERPM (앞으로 명령하는 동안의 중앙값)
        vesc_erpm: ② VESC 가 보고한 ERPM
        odom_v: ③ odom 속도 (m/s)
        셋 중 하나라도 0 이나 NaN 이면 부호를 알 수 없다.

    Returns:
        int: CASES 의 키. (+,+,+)=0, (+,+,−)=1, (+,−,±)=2, (−,−,−)=3, 나머지 UNKNOWN.
        ②가 −면 ③의 부호는 odom 게인 설정에 따라 달라지므로 2 는 ③을 보지 않는다.
    """
    values = np.array([cmd_erpm, vesc_erpm, odom_v], dtype=float)
    if not np.all(np.isfinite(values)) or np.any(values == 0.0):
        return UNKNOWN
    signs = tuple(int(s) for s in np.sign(values))
    if signs == (1, 1, 1):
        return 0
    if signs == (1, 1, -1):
        return 1
    if signs[:2] == (1, -1):
        return 2
    if signs == (-1, -1, -1):
        return 3
    return UNKNOWN


def driving_medians(cmd_t, cmd_erpm, vesc_t, vesc_erpm, odom_t, odom_v, min_erpm, min_count):
    """보낸 ERPM 이 |min_erpm| 을 넘는 시각들에서 세 값의 중앙값을 구한다.

    ②, ③ 은 ① 의 시각으로 옮겨(resample) 같은 순간끼리 비교한다. 정지 구간은 뺀다.
    사람이 명령을 한쪽 방향으로만 줬다고 본다 (전진만, 또는 후진만).

    Args:
        *_t, 값: 같은 시계(초)를 쓰는 시각과 값 배열 세 쌍
        min_erpm: 이보다 작은 |보낸 ERPM| 은 정지로 본다
        min_count: 움직인 샘플이 이보다 적으면 NaN 을 돌려준다

    Returns:
        (cmd, vesc, odom) 중앙값 튜플. 판단할 구간이 없으면 NaN 세 개.
    """
    cmd_t, cmd_erpm = np.asarray(cmd_t, float), np.asarray(cmd_erpm, float)
    driving = np.abs(cmd_erpm) > min_erpm
    if driving.sum() < min_count or len(vesc_t) < 2 or len(odom_t) < 2:
        return (np.nan, np.nan, np.nan)
    t = cmd_t[driving]
    return (float(np.median(cmd_erpm[driving])),
            float(np.median(resample(np.asarray(vesc_t, float), np.asarray(vesc_erpm, float), t))),
            float(np.median(resample(np.asarray(odom_t, float), np.asarray(odom_v, float), t))))
