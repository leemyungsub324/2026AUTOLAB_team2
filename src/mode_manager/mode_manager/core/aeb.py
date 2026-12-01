"""TTC 기반 자동 긴급 제동. rclpy import 금지."""
import numpy as np


def path_ttc(ranges, angles, speed, steer, wheelbase, lidar_x, half_width, margin, fov_deg):
    """지금 조향으로 달릴 경로 위의 점들만 보고 최소 충돌 예상 시간(TTC)을 구한다.

    예전 방식(시야 콘 안의 모든 빔, TTC = (거리 − margin) / (v·cosθ))은 회전 중에
    콘 가장자리(±30°)에 걸린 옆 벽에도 작동했다. 1201 bag 들의 AEB 12번 중 9번이
    ±28~30° 빔에서 걸렸고, 6번은 차 폭 통로 안이 1 m 넘게 비어 있었다.

    방법 (좌표는 후륜축 기준. 점 = LiDAR 좌표 + (lidar_x, 0))
    1. 곡률 κ = tan(steer) / wheelbase. 후륜축은 반지름 R = 1/κ 인 원(중심 (0, R))을 돈다.
    2. 점이 그 원에서 반지름 방향으로 half_width 이내면 경로 위의 점이다.
       직진(κ≈0)이면 |y| <= half_width.
    3. 후륜축이 그 점의 각도까지 가는 호 길이 s 를 구하고, 앞범퍼까지의 거리
       (lidar_x + margin)를 뺀 것을 남은 거리로 본다. 음수면 0.
    4. TTC = 남은 거리 / speed. 경로 위의 점 중 최솟값.

    Args:
        ranges, angles: 같은 길이의 배열 (LiDAR 좌표, REP-103). NaN 은 무시한다.
        speed: 차 속도 (m/s). 0 이하면 inf.
        steer: 조향각 (rad, 왼쪽 +). 마지막으로 내보낸 명령을 쓴다.
        wheelbase: m
        lidar_x: m, 후륜축에서 LiDAR 까지의 전방 거리
        half_width: m, 경로로 볼 반폭 (차 반폭 + 여유)
        margin: m, LiDAR 에서 차 앞끝까지의 거리
        fov_deg: 볼 전체 시야각. LiDAR 앞쪽(x > 0)의 점만 본다.

    Returns:
        float: 초 단위 TTC. 경로 위에 점이 없으면 inf.
    """
    if speed <= 0.0:
        return np.inf
    view = (np.abs(angles) <= np.radians(fov_deg) / 2.0) & np.isfinite(ranges)
    x_lidar = ranges[view] * np.cos(angles[view])
    ahead = x_lidar > 0.0
    x = x_lidar[ahead] + lidar_x
    y = (ranges[view] * np.sin(angles[view]))[ahead]
    if x.size == 0:
        return np.inf
    front = lidar_x + margin
    curvature = np.tan(steer) / wheelbase
    if abs(curvature) < 1e-6:
        in_path = np.abs(y) <= half_width
        arc = x
    else:
        radius = 1.0 / curvature
        in_path = np.abs(np.hypot(x, y - radius) - abs(radius)) <= half_width
        # 중심에서 본 점의 각도와 출발점(후륜축)의 각도 차이 = 후륜축이 돌아야 할 각도
        swept = np.arctan2(x, np.sign(radius) * (radius - y))
        arc = abs(radius) * np.mod(swept, 2.0 * np.pi)
    if not np.any(in_path):
        return np.inf
    gaps = np.maximum(arc[in_path] - front, 0.0)
    return float(np.min(gaps) / speed)


def front_distance(ranges, angles, half_width):
    """차 앞의 폭 2×half_width 통로 안에서 가장 가까운 점까지의 x 거리. 없으면 inf."""
    valid = np.isfinite(ranges)
    x = ranges[valid] * np.cos(angles[valid])
    y = ranges[valid] * np.sin(angles[valid])
    in_path = (x > 0.0) & (np.abs(y) <= half_width)
    return float(x[in_path].min()) if np.any(in_path) else np.inf


def valid_ratio(ranges, angles, fov_deg, fill_deg):
    """시야 안에서 "가까이에 유효 빔이 있는" 빔의 비율. 0에 가까우면 LiDAR가 눈이 먼 것이다.

    빔 하나가 NaN 이어도 좌우 fill_deg 안에 유효 빔이 하나라도 있으면 유효로 센다.
    검은 덕트는 빔이 듬성듬성 빠져서(1201_2018 전방 유효율 중앙값 0.18) 빔 단위로 세면
    멀쩡한 LiDAR 를 눈먼 것으로 본다. fill_deg = 0 이면 빔 단위로 센다.
    """
    in_view = np.abs(angles) <= np.radians(fov_deg) / 2.0
    if not np.any(in_view):
        return 0.0
    valid = np.isfinite(ranges).astype(float)
    if fill_deg > 0.0 and angles.size > 1:
        half = int(np.radians(fill_deg) / abs(angles[1] - angles[0]))
        valid = np.convolve(valid, np.ones(2 * half + 1), mode='same') > 0.0
    return float(np.mean(valid[in_view]))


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
