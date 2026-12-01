"""차선 감시: /scan_int 로 본 통로 가운데와 학습 모델이 본 차선 가운데를 비교한다. rclpy import 금지.

왜
    /scan_int 는 LiDAR + HSV 테이프(+ local_grid 기억)로, 모델은 BEV 영상 전체로 차선을 본다.
    원리가 다르므로 둘이 계속 어긋나면 HSV 오검출이나 local_grid 기억이 틀렸다는 신호다.
    (둘 다 같은 카메라와 BEV 변환을 쓰므로 카메라 보정 오차는 함께 들어가 잘 드러나지 않는다.)

원칙
    감시자는 조향을 바꾸지 않고 속도 상한만 낮춘다. STOP 은 내지 않는다.
    판단할 수 없으면(모델 없음, 통로를 못 구함) NaN 으로 두고 아무것도 하지 않는다.

좌표
    모두 base_link(후륜축) 기준 REP-103: x 전방, y 왼쪽 +. 단위는 m.
"""
import numpy as np


def scan_to_base(ranges, angles, laser_xy):
    """스캔 → base_link(후륜축) 좌표 점.

    Args:
        ranges: (N,) 거리 (m). 무효 빔은 NaN 또는 inf.
        angles: (N,) 각도 (rad). 0 = 정면, 반시계 +.
        laser_xy: TF base_link → laser 의 (x, y) (m).
            yaw 는 0 으로 본다. 장착 yaw 와 뒤집힘은 scan_filter 가 이미 보정하고(규칙 4),
            mount.yaml 의 laser 축 방향은 base_link 와 같다. /scan_int 도 같은 frame 이다.

    Returns:
        (M, 2) 유한한 빔만의 (x, y) (m). M <= N.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    ok = np.isfinite(ranges)
    r, a = ranges[ok], angles[ok]
    return np.column_stack([laser_xy[0] + r * np.cos(a), laser_xy[1] + r * np.sin(a)])


def corridor_centers(points, xs, band_m, min_width_m, max_width_m):
    """각 x 에서 좌우 벽 사이의 가운데 y 를 구한다.

    x_i 마다 |x − x_i| <= band_m 인 점만 본다.
    왼쪽 벽 y_L = y > 0 인 점 중 가장 작은 y (차에 가장 가까운 왼쪽 점),
    오른쪽 벽 y_R = y < 0 인 점 중 가장 큰 y.
    둘 다 있고 폭 y_L − y_R 이 [min_width_m, max_width_m] 안일 때만 (y_L + y_R) / 2.

    Args:
        points: (N, 2) base_link 점 (m).
        xs: (K,) 비교할 x (m).
        band_m: x 띠의 반폭 (m).
        min_width_m, max_width_m: 믿을 통로 폭 (m). 장애물이 좁힌 곳, 한쪽 벽을 놓친 곳을 거른다.

    Returns:
        (K,) 가운데 y (m, 왼쪽 +). 못 구한 칸은 NaN.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    xs = np.asarray(xs, dtype=float)
    centers = np.full(xs.size, np.nan)
    for i, x in enumerate(xs):
        y = points[np.abs(points[:, 0] - x) <= band_m, 1]
        left, right = y[y > 0.0], y[y < 0.0]
        if left.size == 0 or right.size == 0:
            continue
        y_left, y_right = left.min(), right.max()
        if min_width_m <= y_left - y_right <= max_width_m:
            centers[i] = 0.5 * (y_left + y_right)
    return centers


def path_y_at(xs_path, ys_path, xs):
    """경로(waypoint 들)를 xs 에서 선형 보간한 y.

    Args:
        xs_path, ys_path: (M,) 경로 점 (m). xs_path 는 증가 순서가 아니어도 된다 (정렬해서 쓴다).
        xs: (K,) 구할 x (m).

    Returns:
        (K,) y (m). 경로의 x 범위 밖이거나 경로가 비었으면 NaN.
    """
    xs_path = np.asarray(xs_path, dtype=float)
    ys_path = np.asarray(ys_path, dtype=float)
    xs = np.asarray(xs, dtype=float)
    ok = np.isfinite(xs_path) & np.isfinite(ys_path)
    xs_path, ys_path = xs_path[ok], ys_path[ok]
    if xs_path.size == 0:
        return np.full(xs.size, np.nan)
    order = np.argsort(xs_path)
    xs_path, ys_path = xs_path[order], ys_path[order]
    y = np.interp(xs, xs_path, ys_path)
    y[(xs < xs_path[0]) | (xs > xs_path[-1])] = np.nan
    return y


def lane_deviation(centers, model_y, min_valid):
    """통로 가운데와 모델 차선 가운데의 편차.

    Args:
        centers: (K,) corridor_centers 결과 (m, NaN 가능).
        model_y: (K,) 같은 x 에서의 모델 경로 y (m, NaN 가능).
        min_valid: 둘 다 유한한 칸이 이보다 적으면 판단 불가.

    Returns:
        유효한 칸의 |centers − model_y| 중앙값 (m, >= 0). 판단 불가면 NaN.
        중앙값을 쓰는 이유: 칸 한두 개가 엉뚱한 점(반사, 안내판)에 끌려가도 흔들리지 않게.
    """
    diff = np.abs(np.asarray(centers, dtype=float) - np.asarray(model_y, dtype=float))
    diff = diff[np.isfinite(diff)]
    if diff.size < max(int(min_valid), 1):
        return float('nan')
    return float(np.median(diff))


def monitor_deviation(ranges, angles, laser_xy, path_xs, path_ys, p):
    """/scan_int 한 장과 모델 경로 하나로 편차를 구한다. 위 함수들을 순서대로 부르는 조립 함수다.

    Args:
        ranges, angles: /scan_int (laser frame).
        laser_xy: TF base_link → laser 의 (x, y) (m).
        path_xs, path_ys: 모델 waypoint (m, 후륜축 기준).
        p: monitor_* 필드를 가진 파라미터 (ManagerParams).

    Returns:
        편차 (m) 또는 NaN.
    """
    points = scan_to_base(ranges, angles, laser_xy)
    centers = corridor_centers(points, p.monitor_xs_m, p.monitor_band_m,
                               p.monitor_min_width_m, p.monitor_max_width_m)
    model_y = path_y_at(path_xs, path_ys, p.monitor_xs_m)
    return lane_deviation(centers, model_y, p.monitor_min_valid)


class MonitorLatch:
    """편차를 받아 속도 상한을 걸지(capped) 정한다. 히스테리시스가 있다.

    - 상한이 없을 때: dev > dev_threshold_m 인 프레임이 n_bad 번 연속이면 건다.
    - 상한 중: dev <= release_threshold_m 인 프레임이 n_good 번 연속이면 푼다.
      (release_threshold_m < dev_threshold_m 이라 경계에서 깜빡이지 않는다.)
    - 조건이 한 번 깨지면 그 카운터는 0 으로 돌아간다.
    - dev 가 NaN 이거나 suppressed(장애물 회피 중)면 카운터를 진행하지 않는다. 상태와 카운터를 그대로 둔다.
      장애물을 피하는 동안에는 통로 가운데와 차선 가운데가 원래 다르기 때문이다.
    - 단, 상한 중에 NaN 이 nan_release_s 이상 이어지면 푼다. 판단할 수 없는데 계속 묶어 두지 않는다.
    """

    def __init__(self, dev_threshold_m, release_threshold_m, n_bad, n_good, nan_release_s):
        self.dev_threshold_m = dev_threshold_m
        self.release_threshold_m = release_threshold_m
        self.n_bad = n_bad
        self.n_good = n_good
        self.nan_release_s = nan_release_s
        self.capped = False
        self._bad = 0
        self._good = 0
        self._nan_since = None

    def step(self, dev, suppressed, now):
        """편차 하나를 반영한다.

        Args:
            dev: 편차 (m) 또는 NaN (판단 불가).
            suppressed: True 면 카운터를 진행하지 않는다 (장애물 회피 중).
            now: 받은 시각 (s). NaN 지속 시간 판단에만 쓴다.

        Returns:
            capped (bool): True 면 속도 상한을 건다.
        """
        if not np.isfinite(dev):
            if self._nan_since is None:
                self._nan_since = now
            if self.capped and now - self._nan_since >= self.nan_release_s:
                self._release()
            return self.capped
        self._nan_since = None
        if suppressed:
            return self.capped
        if not self.capped:
            self._bad = self._bad + 1 if dev > self.dev_threshold_m else 0
            if self._bad >= self.n_bad:
                self.capped = True
                self._bad = self._good = 0
        else:
            self._good = self._good + 1 if dev <= self.release_threshold_m else 0
            if self._good >= self.n_good:
                self._release()
        return self.capped

    def _release(self):
        self.capped = False
        self._bad = self._good = 0
