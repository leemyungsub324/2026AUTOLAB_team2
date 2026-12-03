"""AEB 교착에서 빠져나오는 짧은 후진 (RECOVER). rclpy import 금지.

AEB로 멈춘 뒤 앞이 aeb_clear_dist 보다 가까운 채로 남으면 AEB가 영원히 풀리지 않는다.
그때 조금 후진하면서 차 머리를 빈 쪽으로 돌려, AEB가 풀릴 기회를 만든다. 약속은 docs/interfaces.md.

스캔 좌표는 REP-103 (LiDAR 원점, x 전방, y 왼쪽 +). 무효 빔은 NaN.
"""
import numpy as np


def free_side(ranges, angles, side_deg):
    """앞쪽 좌우 중 더 빈 쪽. 왼쪽이면 +1, 오른쪽이면 -1.

    왼쪽 (0, side_deg], 오른쪽 [-side_deg, 0) 안의 유효 거리 중앙값을 비교한다.
    한쪽에 유효 빔이 하나도 없으면 그쪽을 비었다고 본다. 같으면 왼쪽(반시계 트랙의 안쪽)이다.
    """
    limit = np.radians(side_deg)
    valid = np.isfinite(ranges)

    def median(mask):
        vals = ranges[mask & valid]
        return float(np.median(vals)) if vals.size else np.inf

    left = median((angles > 0.0) & (angles <= limit))
    right = median((angles < 0.0) & (angles >= -limit))
    return 1.0 if left >= right else -1.0


def rear_blocked(ranges, angles, rear_x, half_width):
    """차 뒤 상자 -rear_x <= x < 0, |y| <= half_width 안에 보이는 점이 있는가.

    TEA 는 뒤 60° 가 사각이라 바로 뒤는 비어 보인다. 이 검사는 옆뒤의 벽만 잡는다.
    """
    valid = np.isfinite(ranges)
    x = ranges[valid] * np.cos(angles[valid])
    y = ranges[valid] * np.sin(angles[valid])
    return bool(np.any((x < 0.0) & (x >= -rear_x) & (np.abs(y) <= half_width)))


class Recovery:
    """RECOVER 상태. mode_manager 가 스캔마다 부른다.

    흐름
        AEB 작동 ──(after_s 동안 안 풀림)──→ 후진 ──(dist 또는 max_s)──→ 정지, 다시 after_s 기다림
        AEB 가 reset_s 넘게 풀려 있으면 시도 횟수를 0으로 되돌린다.
        같은 AEB 에서 max_tries 번 후진해도 안 풀리면 더는 후진하지 않는다.
    """

    def __init__(self, after_s, speed, dist, max_s, max_tries, reset_s):
        self.after_s = after_s
        self.speed = speed          # m/s, 후진 속도의 크기 (양수)
        self.dist = dist            # m
        self.max_s = max_s          # s
        self.max_tries = max_tries
        self.reset_s = reset_s      # s
        self.active = False
        self.tries = 0
        self.steer = 0.0
        self._wait_since = None     # 후진을 기다리기 시작한 시각 (AEB 작동 또는 직전 후진 끝)
        self._started_at = 0.0
        self._moved = 0.0
        self._last_t = 0.0
        self._released_since = None

    @property
    def exhausted(self):
        return self.tries >= self.max_tries

    def on_aeb(self, now, can_reverse, side, max_steer):
        """AEB 가 작동 중인 스캔. 후진을 시작했으면 True.

        Args:
            can_reverse: 뒤가 비었는가 (rear_blocked 의 반대)
            side: free_side 결과 (+1 왼쪽, -1 오른쪽)
            max_steer: rad. 후진할 때 이만큼 꺾는다
        """
        self._released_since = None
        if self._wait_since is None:
            self._wait_since = now
        if self.exhausted or not can_reverse or now - self._wait_since < self.after_s:
            return False
        # 후진할 때 조향을 빈 쪽의 반대로 두면 차 머리가 빈 쪽으로 돈다 (속도 −, 조향 − → 반시계).
        self.active = True
        self.tries += 1
        self.steer = -side * max_steer
        self._started_at = self._last_t = now
        self._moved = 0.0
        return True

    def on_reversing(self, now, speed, can_reverse):
        """후진 중인 스캔. 이동 거리를 쌓고, 다 갔거나 뒤가 막히면 멈춘다.

        Args:
            speed: 실제 속도 (m/s). odom 이 없으면 None 을 주고, 그때는 명령 속도로 셈한다
        """
        moved = abs(speed) if speed is not None else self.speed
        self._moved += moved * (now - self._last_t)
        self._last_t = now
        if self._moved >= self.dist or now - self._started_at >= self.max_s or not can_reverse:
            self.stop(now)

    def on_released(self, now):
        """AEB 가 풀려 있는 스캔. reset_s 넘게 풀려 있으면 시도 횟수를 지운다."""
        self._wait_since = None
        if self._released_since is None:
            self._released_since = now
        if now - self._released_since >= self.reset_s:
            self.tries = 0

    def stop(self, now):
        """후진을 끝낸다 (다 갔거나, 뒤가 막혔거나, LiDAR 를 잃었다). 다시 after_s 를 기다린다."""
        self.active = False
        self._wait_since = now
