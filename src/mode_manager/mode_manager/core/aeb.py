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


def path_ttc(ranges, angles, speed, curvature, half_width, lidar_x, margin):
    """차가 지금 조향 그대로 갈 때 지나갈 길 안의 점만 보고 최소 TTC 를 구한다.

    min_ttc 는 시야 안의 모든 점을 직진 경로로 보고 셈해서, 옆으로 지나칠 박스나 꺾인 벽 모서리에도
    AEB 가 걸렸다 (2026-12-02 autolab 시뮬, 박스 옆 0.35 m 를 지나는데 TTC 0.6 s).

    1. 점을 후륜축 기준으로 옮긴다: x += lidar_x.
    2. 후륜축에서 곡률 curvature (왼쪽 +) 의 원호를 따라간다고 보고, 각 점의
       - 옆 거리 = 원호까지의 거리 (직진이면 |y|)
       - 앞 거리 = 원호를 따라 그 점 옆까지 가는 길이 (직진이면 x)
       를 구한다.
    3. 옆 거리 <= half_width 이고 앞 거리 > lidar_x (LiDAR 보다 앞, 차체 옆이 아님) 인 점만 본다.
    4. TTC = max(앞 거리 - lidar_x - margin, 0) / speed 의 최솟값.

    Args:
        speed: m/s. 0 이하면 inf
        curvature: 1/m, 왼쪽 +. tan(조향각) / wheelbase. 0 이면 직진
        half_width: m, 차 반폭 + 여유
        lidar_x: m, 후륜축 → LiDAR
        margin: m, LiDAR → 차 앞끝

    Returns:
        float: 초. 길 안에 점이 없으면 inf.
    """
    if speed <= 0.0:
        return np.inf
    valid = np.isfinite(ranges)
    x = ranges[valid] * np.cos(angles[valid]) + lidar_x
    y = ranges[valid] * np.sin(angles[valid])
    if curvature == 0.0:
        lateral, along = np.abs(y), x
    else:
        radius = 1.0 / curvature              # 원 중심 (0, radius). 왼쪽으로 돌면 +
        side = np.sign(radius)
        lateral = np.abs(np.hypot(x, y - radius) - abs(radius))
        # 중심에서 본 후륜축 방향 (0, -side) 에서 진행 방향으로 돈 각도
        swept = np.arctan2(x, side * (radius - y))
        along = np.where(swept > 0.0, abs(radius) * swept, -np.inf)
    in_path = (lateral <= half_width) & (along > lidar_x)
    if not np.any(in_path):
        return np.inf
    gaps = np.maximum(along[in_path] - lidar_x - margin, 0.0)
    with np.errstate(over='ignore', divide='ignore'):  # 1e-323 같은 odom (min_ttc 참고)
        return float(np.min(gaps) / speed)


def arc_free(ranges, angles, steer, wheelbase, half_width, lidar_x, margin):
    """조향 steer (rad, 왼쪽 +) 로 계속 갈 때 차 앞끝에서 막히기까지의 거리 (m). 안 막히면 inf.

    path_ttc 에 속도 1 을 넣은 것과 같다 (TTC 가 곧 거리).
    """
    return path_ttc(ranges, angles, 1.0, np.tan(steer) / wheelbase, half_width, lidar_x, margin)


def nearest_clear_steer(ranges, angles, steer, need, max_steer, step, wheelbase, half_width,
                        lidar_x, margin):
    """요청 조향에서 가장 가까우면서 빈 거리가 need 이상인 조향을 찾는다 (조향 안전 필터).

    12/3 bag 에서 AEB 15번 중 10번은 요청 조향만 막혀 있었고 몇 도 덜 꺾으면 지나갈 수 있었다.
    - 1727 17.7 s: 왼쪽 코너 안쪽 덕트에 0.3 m 로 붙은 채 +25° → 안쪽 모서리에 걸림. +10~15° 는 비어 있었다
    - 1726 5.98 s: 폭 1 m 덕트에서 2.5 m/s 로 가다가 DWA 가 +13° → 0° 는 4.5 m 비어 있었다

    1. 요청 조향이 need 만큼 비어 있으면 그대로 쓴다.
    2. 아니면 요청에서 step 씩 좌우로 넓혀 가며 처음으로 need 만큼 빈 조향을 고른다.
       같은 거리면 직진 쪽을 먼저 본다. 후보는 ±max_steer 안.
    3. 어느 쪽도 없으면 요청 조향을 그대로 돌려준다 (AEB 가 세운다).

    Args:
        steer: rad, 제어기가 요청한 조향
        need: m, 차 앞끝에서 이만큼은 비어 있어야 한다
        max_steer, step: rad

    Returns:
        (조향 rad, 그 조향의 빈 거리 m)
    """
    free = arc_free(ranges, angles, steer, wheelbase, half_width, lidar_x, margin)
    if free >= need or step <= 0.0:
        return steer, free
    toward_zero = -1.0 if steer > 0.0 else 1.0
    n = int(np.ceil(2.0 * max_steer / step))
    for k in range(1, n + 1):
        for sign in (toward_zero, -toward_zero):
            candidate = steer + sign * k * step
            if abs(candidate) > max_steer + 1e-9:
                continue
            f = arc_free(ranges, angles, candidate, wheelbase, half_width, lidar_x, margin)
            if f >= need:
                return float(candidate), f
    return steer, free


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
