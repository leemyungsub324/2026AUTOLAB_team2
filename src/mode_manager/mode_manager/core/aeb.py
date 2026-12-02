"""TTC 기반 자동 긴급 제동. rclpy import 금지."""
import numpy as np


def min_ttc(ranges, angles, speed, fov_deg, margin):
    """전방 빔들의 최소 충돌 예상 시간(TTC)을 구한다.

    각 빔의 TTC = (거리 − margin) / (speed × cosθ).
    옆으로 갈수록 cosθ가 작아져서, 나란히 지나가는 벽은 TTC가 크게 나온다.

    Args:
        ranges, angles: 같은 길이의 배열. NaN은 무시한다.
        speed: 차 속도 (m/s). 0 이하면 앞으로 가지 않으므로 inf.
        fov_deg: 볼 전체 시야각
        margin: m, LiDAR에서 차 앞끝까지의 거리

    Returns:
        float: 초 단위 TTC. 볼 빔이 없으면 inf.
    """
    if speed <= 0.0:
        return np.inf
    in_view = (np.abs(angles) <= np.radians(fov_deg) / 2.0) & np.isfinite(ranges)
    if not np.any(in_view):
        return np.inf
    gaps = np.maximum(ranges[in_view] - margin, 0.0)
    # 서 있는 차의 odom 은 1e-323 같은 아주 작은 양수일 수 있다 (시뮬 실측). 그때 나눗셈은 inf 가 맞는 답이고
    # 경고만 시끄러우므로 끈다.
    with np.errstate(over='ignore', divide='ignore'):
        return float(np.min(gaps / (speed * np.cos(angles[in_view]))))


def front_distance(ranges, angles, half_width):
    """차 앞의 폭 2×half_width 통로 안에서 가장 가까운 점까지의 x 거리. 없으면 inf."""
    valid = np.isfinite(ranges)
    x = ranges[valid] * np.cos(angles[valid])
    y = ranges[valid] * np.sin(angles[valid])
    in_path = (x > 0.0) & (np.abs(y) <= half_width)
    return float(x[in_path].min()) if np.any(in_path) else np.inf


def valid_ratio(ranges, angles, fov_deg):
    """시야 안에서 유효 빔의 비율. 0에 가까우면 LiDAR가 눈이 먼 것이다."""
    in_view = np.abs(angles) <= np.radians(fov_deg) / 2.0
    return float(np.mean(np.isfinite(ranges[in_view]))) if np.any(in_view) else 0.0


class AebLatch:
    """AEB의 작동과 해제를 판단한다.

    차가 멈추면 TTC는 항상 inf가 된다. 그래서 TTC만 보고 해제하면 "멈춤 → 해제 → 출발 →
    다시 작동"을 반복하며 장애물로 조금씩 다가간다. 해제에는 전방이 실제로 비었는지를
    거리로 확인하고, 최소 유지 시간도 둔다.
    """

    def __init__(self, ttc_engage_s, n_engage, hold_s, clear_dist, n_release):
        self.ttc_engage_s = ttc_engage_s
        self.n_engage = n_engage
        self.hold_s = hold_s
        self.clear_dist = clear_dist
        self.n_release = n_release
        self.active = False
        self._engage_count = 0
        self._release_count = 0
        self._engaged_at = 0.0

    def update(self, ttc, front_dist, now):
        """스캔 하나를 반영하고 AEB 작동 여부를 돌려준다."""
        if not self.active:
            self._engage_count = self._engage_count + 1 if ttc < self.ttc_engage_s else 0
            if self._engage_count >= self.n_engage:
                self.active = True
                self._engaged_at = now
                self._release_count = 0
        else:
            clear = ttc >= self.ttc_engage_s and front_dist > self.clear_dist
            self._release_count = self._release_count + 1 if clear else 0
            held_enough = now - self._engaged_at >= self.hold_s
            if held_enough and self._release_count >= self.n_release:
                self.active = False
                self._engage_count = 0
        return self.active
