"""DWA (Dynamic Window Approach) 의 Ackermann 판 (담당: 라이다): 차가 실제로 그릴 수 있는 원호만 후보로 놓고 고른다.

Follow the Gap 은 "가장 깊은 틈" 방향을 고르고, 그 방향으로 정말 갈 수 있는지는 보지 않는다.
12/1 실차(1201_2025, 54.8 s)에서 통로가 바깥쪽으로 움푹 넓어진 오른쪽 코너를 만나자
차가 그 움푹한 곳(안에 박스)으로 들어가 오른쪽 최대 조향 13° 로는 빠져나오지 못했다.

여기서는 후보마다 차 몸통이 지나갈 길을 직접 그려 보고 고른다.
1. 지연(latency) 동안은 지금 조향으로 간다. 그 뒤 조향 변화율만큼 걸려 새 조향에 닿는다.
2. 1단 원호: 후보 조향 δ1 으로 commit_dist 만큼 간다. 좌우 한계가 다르다 (왼쪽 20°, 오른쪽 13°).
3. 2단 원호: 1단 끝에서 다시 n_branch 개로 갈라 horizon 까지 간다.
   "1단은 안전한데 그 뒤로는 어디로 가도 막히는" 후보(막다른 곳)를 여기서 걸러낸다.
4. 점수: 여유 거리(최솟값과 경로 평균) + 2단까지 막히지 않은 길이 + 끝에서 정면으로 트인 거리 + 앞으로 간 거리 − 조향 변화.

무효 빔(검은 덕트에서 TEA 빔이 안 돌아오는 것)은 unknown_range 에 장애물이 있는 것으로 본다.
빈 곳으로 보면 벽 쪽 원호가 안전해 보이고, 0 으로 보면 앞이 다 막혀 보인다.

좌표: 스캔은 LiDAR 기준 REP-103 (x 전방, y 왼쪽 +, 각도 반시계 +), 무효는 NaN.
원호와 출력 목표점은 후륜축(base_link) 기준. LiDAR 는 후륜축에서 lidar_x 앞.
rclpy 를 import 하지 않는다. numpy 와 OpenCV 만 쓴다. (팀 규칙 1)
OpenCV 가 있으면 장애물 점으로 거리 지도(distance transform)를 한 번 만들어 원호 검사를 빠르게 한다.
"""
from dataclasses import dataclass, field, replace

import numpy as np

try:
    import cv2
except ImportError:  # OpenCV 가 없으면 점과의 거리를 직접 계산한다 (느리다)
    cv2 = None


@dataclass(frozen=True)
class DwaParams:
    """dwa_planner 노드 파라미터. 값은 bringup/config/safe.yaml 의 dwa_planner 에 있다 (코드에 기본값 없음)."""

    # 차량 (12/1 컨트롤 담당 실측)
    wheelbase: float  # m
    lidar_x: float  # m, 후륜축 → LiDAR. 실측 전 임시값 (mount.yaml 과 맞춘다)
    max_steer_left_deg: float  # 왼쪽 최대 조향
    max_steer_right_deg: float  # 오른쪽 최대 조향 (서보 상한 0.85 때문)
    body_circles_x: list  # m, 몸통을 덮는 원의 중심 x (후륜축 기준)
    body_radius: float  # m, 원 반지름. 차폭 0.288 의 절반 + 여유 1.6 cm

    # 후보 궤적
    n_steer: int  # 1단 조향 후보 수
    n_branch: int  # 2단 조향 후보 수
    commit_dist: float  # m, 1단 원호 길이
    horizon: float  # m, 1단 + 2단 길이. 오른쪽 0.5 m 비키는 데 전진 약 1.4 m 가 든다
    step: float  # m, 원호 위 점 간격
    latency: float  # s, 명령 → 바퀴. 이 동안은 지금 조향
    max_steer_rate_deg: float  # °/s, 서보 변화율. 0 이면 바로 바뀐다고 본다
    plan_speed: float  # m/s, 지연 구간 길이 계산용 속도 (odom 이 없을 때)

    # 스캔 → 장애물 점
    max_range: float  # m, 이보다 먼 점은 버린다
    unknown_range: float  # m, 무효 빔을 이 거리의 장애물로 본다. 0 이면 무효 빔을 버린다
    #   horizon 끝에서 차 앞끝이 닿는 거리(약 horizon + 0.45 m)보다 멀어야 한다. 가까우면 덕트에서
    #   정면 빔이 빠질 때(1201_2018: 1.2 m 밖 거의 무효) 앞이 막힌 것으로 보여 늘 멈춘다.
    fov_deg: float  # 쓸 시야각. 뒤쪽 점은 원호와 안 겹친다
    voxel: float  # m, 점을 이 격자로 솎는다 (연산량)
    grid_res: float  # m, 거리 지도 격자 (OpenCV 있을 때)

    # 점수
    clear_cap: float  # m, 여유 거리는 이 이상이면 같은 점수
    clear_mean_ratio: float  # 여유 점수 = (1−r)·최솟값 + r·경로 평균. 평균이 있어야 치우친 차가 가운데로 돌아온다
    free_cap: float  # m, 끝에서 정면 트인 거리 상한
    probe_half_width: float  # m, 끝에서 정면을 볼 띠의 반폭
    max_end_heading_deg: float  # 원호 끝 방향이 처음보다 이 이상 돌아가 있으면 끝의 트인 거리를 세지 않는다
    w_clear: float
    w_path: float  # 2단까지 막히지 않은 비율
    w_end_free: float  # 끝에서 정면으로 트인 거리 (막다른 곳 벌점)
    w_progress: float  # 처음 방향으로 간 거리
    w_smooth: float  # 지난 조향과의 차이
    w_goal: float  # 목표점(goal)이 주어졌을 때: 그쪽으로 가까워진 거리
    min_free: float  # m, 고른 원호가 이보다 짧게 막히면 valid=False (멈춤)

    # 출력
    target_dist: float  # m, 목표점: 고른 1단 원호를 현재 위치에서 이 길이만큼 간 점
    front_half_deg: float  # clearance 를 잴 정면 범위
    # ---- 고속 (DH_1208_DWA_fast). max_lat_accel 이나 brake_decel 이 0 이면 모두 꺼진다 (safe 는 0)
    max_lat_accel: float  # m/s², 옆 가속도. 속도에 따라 1단 조향을 줄이고, 고른 길의 곡률로 속도를 정한다
    brake_decel: float  # m/s², 계획에 쓸 감속. 막힌 곳 앞에서 설 속도, 코스 기억 코너 앞 감속
    stop_margin: float  # m, 막힌 곳 앞에 남길 거리
    horizon_time: float  # s, horizon 을 속도 × 이 시간 이상으로 (max_range 까지). 0 이면 고정
    commit_time: float  # s, commit_dist 를 속도 × 이 시간 이상으로. 0 이면 고정
    corner_radius: float  # m, 코스 기억의 큰 코너를 돌 반지름. 코너 속도 = sqrt(max_lat_accel × 반지름)
    clear_slow: float  # m, 고른 길 1단의 최소 여유가 이 이하면 follow_min_speed. clear_fast 와 같으면 끔
    clear_fast: float  # m, 이 이상이면 follow_max_speed
    plan_rise: float  # m/s², 계획 속도를 올릴 때 이 기울기까지만 (smooth_plan). 0 이면 끔
    tail_gentlest: bool  # True: 2단 곡률 속도를 고른 2단이 아니라 끝까지 안 막히는 2단 중 가장 완만한 것으로 본다 (12/12)
    tail_credit_clear: float  # m, tail_credit 은 고른 1단 최소 여유가 이 이상일 때만 (좁은 S 자에서는 지금 맞춘다). 0 = 늘
    tail_credit: bool  # True: 2단 곡률 속도까지 1단 길이 안에서 줄이면 된다고 본다 (12/10). False: 지금 바로 맞춘다 (12/11)
    # 12/17 (1216 bag 박스 앞 과감속). clear 항을 "지금 바로"가 아니라 "그 좁은 곳에 닿을 때까지" 맞춘다 (plan_terms 3)
    clear_credit: bool  # True: 1단 점마다 그 점의 여유 속도까지 brake_decel 로 줄일 거리를 준다. False: 1단 최소 여유로 지금 맞춘다
    # 12/17: 편의 항(stop 을 뺀 나머지)의 한 장짜리 급락을 거른다 (despike_plan). 최근 n 장의 중앙값. 1 이면 끔
    plan_despike_n: int
    # 추종 노드(wall_follow)의 speed_from_front 값. 계획 속도를 /path_dwa 의 clearance 로 바꿔 보낼 때 쓴다 (test_config 가 같은지 본다)
    follow_min_speed: float
    follow_max_speed: float
    follow_slow_dist: float
    follow_fast_dist: float
    # 노드만 쓴다: /mode 가 LANE 이면 스캔 N 장에 한 장만 계산한다 (1 = 매 장). 차선 구간에서는 DWA 출력을 쓰지 않는다
    lane_every_n: int


@dataclass
class DwaResult:
    """고른 결과와 그림용 정보."""

    valid: bool
    steer: float                      # rad, 고른 1단 조향 (왼쪽 +)
    free_len: float                   # m, 고른 길(지연+1단+최선 2단)의 막히지 않은 길이
    clearance: float                  # m, 정면 ±front_half_deg 최솟값 (팀 LocalPath 와 같은 뜻)
    target: np.ndarray                # (2,) 목표점 x, y (후륜축 기준)
    steers: np.ndarray = field(default_factory=lambda: np.empty(0))   # 1단 후보
    scores: np.ndarray = field(default_factory=lambda: np.empty(0))   # 후보 점수 (불가는 -inf)
    paths: list = field(default_factory=list)   # 후보별 (지연+1단+최선 2단) 경로 (K, 3) x, y, yaw
    points: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))  # 쓴 장애물 점
    tail_steer: float = 0.0  # rad, 고른 길의 2단 조향 (속도 계획)
    horizon: float = 0.0  # m, 이번에 쓴 horizon
    stem_clear: float = float('inf')  # m, 고른 길 1단(지연+commit)의 최소 여유
    tail_gentle: float = 0.0  # rad, 고른 1단 뒤 끝까지 안 막히는 2단 중 가장 완만한 조향 (없으면 tail_steer)
    stem_s: np.ndarray = field(default_factory=lambda: np.empty(0))   # 고른 1단 점들의 차에서부터 길이 (m)
    stem_c: np.ndarray = field(default_factory=lambda: np.empty(0))   # 그 점들의 여유 (m). clear_credit 이 쓴다


# ---------------------------------------------------------------- 기하

def arc(x0, y0, th0, kappa, length, step):
    """(x0, y0, th0) 에서 곡률 kappa 로 length 만큼 간 원호 위의 점들 (첫 점 제외). (K, 3)"""
    n = max(1, int(np.ceil(length / step)))
    s = np.linspace(length / n, length, n)
    th = th0 + kappa * s
    if abs(kappa) < 1e-9:
        x = x0 + s * np.cos(th0)
        y = y0 + s * np.sin(th0)
    else:
        x = x0 + (np.sin(th) - np.sin(th0)) / kappa
        y = y0 - (np.cos(th) - np.cos(th0)) / kappa
    return np.stack([x, y, th], axis=1)


def steer_to_kappa(steer, wheelbase):
    return np.tan(steer) / wheelbase


def scan_points(ranges, angles, p):
    """스캔 → 후륜축 기준 장애물 점 (N, 2). 무효 빔은 unknown_range 에 둔다. 격자로 솎는다."""
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    keep = np.abs(angles) <= np.radians(p.fov_deg) / 2.0
    r, a = ranges[keep], angles[keep]
    valid = np.isfinite(r) & (r > 0.0)
    rr = np.where(valid, r, p.unknown_range if p.unknown_range > 0 else np.nan)
    use = np.isfinite(rr) & (rr <= p.max_range)
    pts = np.stack([p.lidar_x + rr[use] * np.cos(a[use]), rr[use] * np.sin(a[use])], axis=1)
    if len(pts) and p.voxel > 0:
        _, idx = np.unique(np.round(pts / p.voxel).astype(np.int64), axis=0, return_index=True)
        pts = pts[np.sort(idx)]
    return pts


def carry_points(points, dx, dy, dyaw):
    """지난 프레임의 점을 차가 (dx, dy, dyaw) 만큼 움직인 뒤의 좌표로 옮긴다.

    노드가 최근 몇 장의 스캔을 기억해 드롭아웃을 메울 때 쓴다. dx, dy 는 지난 프레임 기준 이동.
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 2) - np.array([dx, dy])
    c, s = np.cos(-dyaw), np.sin(-dyaw)
    return np.stack([c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]], axis=1)


def distance_field(points, p):
    """장애물 점 → 격자마다 가장 가까운 점까지 거리 (m). OpenCV 가 없거나 점이 없으면 None.

    Returns: (field, x0, y0, res). field[i, j] 는 (x0 + j·res, y0 + i·res) 의 거리.
    """
    if cv2 is None or len(points) == 0:
        return None
    res = p.grid_res
    reach = p.max_range + 1.0
    x0, y0 = -1.0, -reach
    w, h = int(np.ceil((reach - x0) / res)) + 1, int(np.ceil(2 * reach / res)) + 1
    occ = np.full((h, w), 255, dtype=np.uint8)
    j = np.clip(np.round((points[:, 0] - x0) / res).astype(int), 0, w - 1)
    i = np.clip(np.round((points[:, 1] - y0) / res).astype(int), 0, h - 1)
    occ[i, j] = 0
    field = cv2.distanceTransform(occ, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * res
    return field, x0, y0, res


def clearance_along(poses, points, p, field=None):
    """경로 위 자세마다 몸통 원과 가장 가까운 점까지의 여유 (m). 음수면 부딪힌다. (K,)"""
    if len(points) == 0:
        return np.full(len(poses), np.inf)
    cx = np.asarray(p.body_circles_x, dtype=float)
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    centers = np.stack([poses[:, 0:1] + c * cx, poses[:, 1:2] + s * cx], axis=2).reshape(-1, 2)
    if field is not None:
        grid, x0, y0, res = field
        h, w = grid.shape
        j = np.round((centers[:, 0] - x0) / res).astype(int)
        i = np.round((centers[:, 1] - y0) / res).astype(int)
        inside = (j >= 0) & (j < w) & (i >= 0) & (i < h)
        d = np.full(len(centers), p.max_range)
        d[inside] = grid[i[inside], j[inside]]
    else:
        d = np.sqrt(((centers[:, None, :] - points[None, :, :]) ** 2).sum(axis=2).min(axis=1))
    return d.reshape(len(poses), len(cx)).min(axis=1) - p.body_radius


def free_length(clear, step):
    """처음으로 부딪히기 전까지의 길이 (m)."""
    hit = np.flatnonzero(clear < 0.0)
    return (hit[0] if len(hit) else len(clear)) * step


def probe_ahead(pose, points, p):
    """pose 에서 정면 방향, 반폭 probe_half_width 띠 안의 가장 가까운 점까지 거리. 상한 free_cap."""
    if len(points) == 0:
        return p.free_cap
    d = points - pose[:2]
    c, s = np.cos(pose[2]), np.sin(pose[2])
    along = c * d[:, 0] + s * d[:, 1]
    side = -s * d[:, 0] + c * d[:, 1]
    inside = (along > 0.0) & (np.abs(side) <= p.probe_half_width)
    return float(min(along[inside].min(), p.free_cap)) if inside.any() else p.free_cap


# ---------------------------------------------------------------- 선택

def steer_candidates(n, p):
    """오른쪽 한계 ~ 왼쪽 한계를 n 개로. 직진(0)을 꼭 넣고, 좌우는 한계에 비례해 나눈다."""
    left, right = np.radians(p.max_steer_left_deg), np.radians(p.max_steer_right_deg)
    n_left = int(round((n - 1) * left / (left + right)))
    n_right = max(n - 1 - n_left, 1)
    n_left = max(n_left, 1)
    return np.concatenate([np.linspace(-right, 0.0, n_right + 1)[:-1], [0.0],
                           np.linspace(0.0, left, n_left + 1)[1:]])


def lead_in(prev_steer, steer, speed, p):
    """지연 + 조향 변화 구간. (K, 3) 자세. 첫 점은 원점."""
    start = np.zeros((1, 3))
    segs = [start]
    pose = start[0]
    d_lat = max(speed, 0.0) * p.latency
    if d_lat > 1e-6:
        seg = arc(*pose, steer_to_kappa(prev_steer, p.wheelbase), d_lat, p.step)
        segs.append(seg)
        pose = seg[-1]
    if p.max_steer_rate_deg > 0 and abs(steer - prev_steer) > 1e-6:
        d_tr = max(speed, 0.0) * abs(steer - prev_steer) / np.radians(p.max_steer_rate_deg)
        if d_tr > 1e-6:  # 변화 구간은 평균 조향으로 근사
            seg = arc(*pose, steer_to_kappa((steer + prev_steer) / 2.0, p.wheelbase), d_tr, p.step)
            segs.append(seg)
    return np.vstack(segs)


def fast_on(p):
    return p.max_lat_accel > 0.0 and p.brake_decel > 0.0


def lat_limit(p, v):
    """속도 v 로 돌 때 옆 가속도가 max_lat_accel 을 넘지 않는 조향 한계로 줄인 p."""
    if not fast_on(p):
        return p
    v = max(v, p.follow_min_speed, 1e-3)
    lim = np.degrees(np.arctan(p.wheelbase * p.max_lat_accel / v ** 2))
    if lim >= max(p.max_steer_left_deg, p.max_steer_right_deg):
        return p
    return replace(p, max_steer_left_deg=min(p.max_steer_left_deg, lim),
                   max_steer_right_deg=min(p.max_steer_right_deg, lim))


def speed_limited(p, speed):
    """속도에 맞춘 (1단 파라미터, 2단 파라미터). 끄면 (p, p).

    1단: 지금 속도로 조향한다고 본다 (속도 명령도 같은 지연 뒤에 먹으니 꺾기 시작할 때 아직 지금 속도다).
    2단: 한계 그대로. 큰 2단을 고르면 plan_speed 가 지금부터 그 곡률의 속도로 줄인다 → 코너 앞에서 미리 감속.
    horizon, commit_dist: 속도 × horizon_time, commit_time 이 더 길면 늘린다.
    """
    if not fast_on(p):
        return p, p
    v = max(float(speed or 0.0), 0.0)
    over = {}
    if p.horizon_time > 0.0:
        h = min(max(p.horizon, v * p.horizon_time), p.max_range)
        if h > p.horizon:
            over['horizon'] = h
    if p.commit_time > 0.0:
        c = min(max(p.commit_dist, v * p.commit_time), over.get('horizon', p.horizon) - 2 * p.step)
        if c > p.commit_dist:
            over['commit_dist'] = c
    if over:
        p = replace(p, **over)
    return lat_limit(p, v), p


def stop_speed(dist, p):
    """dist 안에 서려면 낼 수 있는 속도. 지연 동안 v × latency 를 더 가고, brake_decel 로 선다."""
    d = max(dist - p.stop_margin, 0.0)
    a, t = p.brake_decel, p.latency
    return float(-a * t + np.sqrt((a * t) ** 2 + 2.0 * a * d))   # v t + v²/(2a) = d 의 양의 해


def clear_speed(stem_s, stem_c, speed, p):
    """좁은 틈 속도 (clear_credit). 1단의 각 점에 닿을 때 그 점의 여유 속도 이하가 되게 지금 낼 수 있는 최고 속도.

    점 i 의 여유 속도 v_i = interp(여유_i, [clear_slow, clear_fast], [follow_min_speed, follow_max_speed]).
    그 점까지 길이 s_i 에서 지연 동안 간 거리(speed × latency)를 빼고 brake_decel 로 줄인다:
        v <= sqrt(v_i² + 2 · brake_decel · max(s_i − speed · latency, 0))
    그 최솟값을 낸다. 가장 좁은 곳이 차 바로 옆(s_i 가 지연 거리 안)이면 예전처럼 지금 맞춘다.

    1216 bag: 박스가 1 m 앞인데 박스 옆을 지날 원호의 최소 여유(0.00~0.06 m)로 지금 0.6~1.5 m/s 로 줄였다
    (1216_2307 18.75 s, 20.35 s). 좁은 곳에 닿을 때만 그 속도면 된다.
    """
    v_i = np.interp(stem_c, [p.clear_slow, p.clear_fast], [p.follow_min_speed, p.follow_max_speed])
    lead = np.maximum(np.asarray(stem_s, dtype=float) - max(float(speed or 0.0), 0.0) * p.latency, 0.0)
    return float(min(np.min(np.sqrt(v_i ** 2 + 2.0 * p.brake_decel * lead)), p.follow_max_speed))


def despike_plan(terms, history, p):
    """계획 속도 항목들 → (거를 값, 새 history). stop 은 그대로, 나머지(편의 항)의 최솟값은 최근 n 장의 중앙값.

    1216 bag 6개의 덕트(WALL/GAP) 스캔 중 4~6 % 에서 계획 속도가 한 장만 앞뒤의 70 % 아래로 떨어졌다
    (80 % 가 clear: 고르는 원호가 ±3° 바뀌면 박스 옆 여유가 0.00 ↔ 0.06 m 로 뛴다). smooth_plan 은 내릴 때 바로,
    올릴 때 plan_rise 로 천천히라서 한 장짜리 급락이 0.3~0.5 s 동안 남았다 (계획 속도가 앞뒤 중앙값의 85 % 아래인
    시간 33~39 %). 중앙값은 두 장 연속으로 낮아야 내려가니 진짜 감속은 한 장(50 ms) 늦을 뿐이다.
    stop(고른 길 안에 설 속도)은 안전 항이라 거르지 않는다.

    Args:
        terms: plan_terms 의 dict. 비어 있으면 (inf, []) — safe 프로필
        history: 지난 편의 항 최솟값들 (이 함수가 돌려준 것). 길 없음(valid=False) 뒤에는 [] 로 다시 시작
    Returns:
        (float, list)
    """
    if not terms:
        return float('inf'), []
    comfort = [v for k, v in terms.items() if k != 'stop']
    stop = terms.get('stop', float('inf'))
    if not comfort:
        return float(stop), []
    n = max(int(p.plan_despike_n), 1)
    history = (list(history) + [min(comfort)])[-n:]
    return float(min(np.median(history), stop)), history


def plan_terms(r, p, corner_dist=None, speed=0.0):
    """고른 길로 낼 속도 상한을 항목별로 (m/s). 끄면 빈 dict. plan_speed 는 이 중 가장 작은 값이다.

    항목 이름: curve(1단 곡률), tail(2단 곡률), stop(설 거리), clear(좁은 틈), corner(코스 기억 코너).
    /dwa_state 에 어느 항이 속도를 정했는지 내서 깜빡임 원인을 나눈다 (TODO week15 3).

    1. 고른 길의 곡률. 1단: v <= sqrt(max_lat_accel / 곡률).
       2단: 2단 시작까지 남은 1단 길이에서 brake_decel 로 줄여 2단 곡률 속도가 되게.
       v <= sqrt(v_2단² + 2 · brake_decel · max(commit_dist − v · latency, 0)). 지연 동안 간 거리는 빼서 보수적으로 본다.
       2단을 아예 안 보면 다음 스캔도 또 미뤄서(지평선이 차와 같이 간다) 1단이 막혀서야 줄였다
       (시뮬 2.0 m/s, S자 굽이 충돌). 12/10 전에는 2단도 지금 바로 그 속도로 줄였는데, 덕트 직선에서 2단이 21° 로
       꺾이기만 해도 1.59 m/s 에 묶였다 (1210_1513 덕트 스캔의 10 %). 진짜 코너는 4(코스 기억)와 2(설 거리)가 잡는다.
       tail_credit 이 False 면 줄일 거리를 주지 않는다 (12/11). 팀 설정 + 가감속·미끄러짐 시뮬(박스 없음, 3번 × 2방향)에서
       줄일 거리를 주면 3/6 완주(충돌 1), 안 주면 5/6 (충돌 0, 최고 3.0). 거리를 주면 다음 스캔도 또 주므로 결국 미룬다.
    2. 고른 길의 막히지 않은 길이 안에 설 수 있게.
    3. 좁은 틈: 1단 최소 여유를 clear_slow~clear_fast 사이에서 속도로 보간 (박스 옆을 빠르게 스치지 않게).
       clear_credit 이면 1단 점마다 "그 점에 닿을 때 그 점의 여유 속도"가 되도록 줄일 거리를 준다 (clear_speed).
    4. corner_dist (코스 기억의 다음 큰 코너 꼭짓점까지): 코너 속도까지 그 앞에서 줄일 수 있게.
       라이다는 max_range 안만 보니 빠를 때 코너를 일찍 아는 것은 코스 기억뿐이다.
    """
    if not fast_on(p):
        return {}
    p = speed_limited(p, speed)[0]
    a, b = p.max_lat_accel, p.brake_decel

    def curve_speed(steer):
        k = abs(steer_to_kappa(steer, p.wheelbase))
        return float('inf') if k < 1e-6 else float(np.sqrt(a / k))
    brake_len = max(p.commit_dist - max(float(speed or 0.0), 0.0) * p.latency, 0.0) if (p.tail_credit and r.stem_clear >= p.tail_credit_clear) else 0.0
    out = {'curve': curve_speed(r.steer),
           'tail': float(np.sqrt(curve_speed(r.tail_gentle if p.tail_gentlest else r.tail_steer) ** 2
                                 + 2.0 * b * brake_len)),
           'stop': stop_speed(r.free_len, p)}
    if p.clear_fast > p.clear_slow:
        if p.clear_credit and len(r.stem_c):
            out['clear'] = clear_speed(r.stem_s, r.stem_c, speed, p)
        else:
            out['clear'] = float(np.interp(r.stem_clear, [p.clear_slow, p.clear_fast],
                                           [p.follow_min_speed, p.follow_max_speed]))
    if corner_dist is not None and np.isfinite(corner_dist):
        d = max(corner_dist - p.corner_radius, 0.0)   # 꼭짓점보다 반지름만큼 앞에서 꺾기 시작한다
        out['corner'] = float(np.sqrt(a * p.corner_radius + 2.0 * b * d))
    return out


def plan_speed(r, p, corner_dist=None, speed=0.0):
    """고른 길로 낼 속도 상한 (m/s). plan_terms 의 최솟값. 끄면 inf."""
    t = plan_terms(r, p, corner_dist, speed)
    return min(t.values()) if t else float('inf')


def smooth_plan(v, v_prev, dt, p):
    """계획 속도를 올릴 때만 plan_rise (m/s²) 로 천천히, 내릴 때는 바로.

    1916 53.0~53.7 s: v_plan 이 프레임마다 1.0 ↔ 3.1 을 오갔다. 높은 프레임마다 mode_manager 가속 램프가 다시 올라
    실제 감속이 약 0.5 s 늦었다. plan_rise 를 차의 가속 한계(mode_manager max_accel)와 같게 두면 차가 실제로 낼 수 있는
    가속은 그대로이고, 한 프레임짜리 높은 값만 걸러진다. 0 이면 끈다. v_prev 가 없거나 inf 면 그대로.
    """
    if p.plan_rise <= 0.0 or v_prev is None or not np.isfinite(v_prev) or not np.isfinite(v) or v <= v_prev:
        return float(v)
    return float(min(v, v_prev + p.plan_rise * max(dt, 0.0)))


def speed_to_clearance(v, clearance, p):
    """계획 속도 v 를 추종 노드가 그 속도를 내게 하는 clearance 로 바꾼다 (/path_dwa 에 속도 칸이 없다).

    추종 노드는 speed_from_front(clearance): slow_dist 이하 min_speed, fast_dist 이상 max_speed, 사이는 직선.
    그 역함수에 v 를 넣고, 원래 clearance 보다 크게는 보내지 않는다 (AEB·ttc_cap 이 쓰는 값이 늘지 않게).
    min_speed 아래는 표현할 수 없다: 그때는 slow_dist 를 보내고, 서는 것은 AEB 가 맡는다.
    """
    if not np.isfinite(v) or v >= p.follow_max_speed:
        return float(clearance)
    span = max(p.follow_max_speed - p.follow_min_speed, 1e-6)
    c = p.follow_slow_dist + (max(v, p.follow_min_speed) - p.follow_min_speed) / span * (
        p.follow_fast_dist - p.follow_slow_dist)
    return float(min(clearance, c))


def select(ranges, angles, p, prev_steer=0.0, speed=None, extra_points=None, goal=None):
    """스캔 하나로 1단 조향을 고른다. DwaResult 를 돌려준다.

    goal: 후륜축 기준 (x, y) 점 또는 None. 주면 "그 점에 가까워진 거리"를 점수에 더한다.
      지역 계획만으로는 코너 바깥의 움푹한 곳과 진짜 출구를 구분할 수 없다 (둘 다 빈 공간이다).
      통로 방향(팀 wall.corridor_heading), 코너 방향, 트랙 경로 같은 "어디로 가야 하는지"를 여기로 넣는다.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    pts = scan_points(ranges, angles, p)
    # 트인 거리(probe_ahead)는 실제로 돌아온 점만으로 잰다. 무효 빔을 둔 unknown_range 의 가상 벽은 충돌 검사용이다.
    # 가상 벽까지 세면 정확히 직진하는 원호만 그 점들에 걸려 손해를 보고, 살짝 비켜 가는 원호가 이긴다 (12/3 테스트).
    known = scan_points(ranges, angles, replace(p, unknown_range=0.0))
    if extra_points is not None and len(extra_points):
        extra = np.asarray(extra_points, dtype=float).reshape(-1, 2)
        pts, known = np.vstack([pts, extra]), np.vstack([known, extra])
    v = p.plan_speed if speed is None else max(float(speed), 0.0)
    field = distance_field(pts, p)

    front = np.abs(angles) <= np.radians(p.front_half_deg)
    fr = ranges[front]
    fr = fr[np.isfinite(fr) & (fr > 0)]
    clearance = float(fr.min()) if len(fr) else float('inf')

    p, p_tail = speed_limited(p, v)
    steers = steer_candidates(p.n_steer, p)
    branches = steer_candidates(p.n_branch, p_tail)
    branch_len = max(p.horizon - p.commit_dist, p.step)
    tail_steers = np.zeros(len(steers))
    tail_gentle = np.full(len(steers), np.nan)
    stem_clears = np.full(len(steers), np.inf)
    stem_profiles = []
    scores = np.full(len(steers), -np.inf)
    free = np.zeros(len(steers))
    paths = []
    steer_span = np.radians(p.max_steer_left_deg + p.max_steer_right_deg)
    for k, d1 in enumerate(steers):
        head = lead_in(prev_steer, d1, v, p)
        first = arc(*head[-1], steer_to_kappa(d1, p.wheelbase), p.commit_dist, p.step)
        stem = np.vstack([head, first])
        c_stem = clearance_along(stem, pts, p, field)
        stem_free = free_length(c_stem, p.step)
        stem_clears[k] = float(c_stem.min()) if len(c_stem) else np.inf
        stem_profiles.append((np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(stem[:, :2], axis=0).T))]), c_stem))
        best, best_path, best_free = -np.inf, stem, stem_free
        if stem_free >= len(stem) * p.step - 1e-9:      # 1단까지 안 부딪힐 때만 2단을 본다
            for d2 in branches:
                tail = arc(*stem[-1], steer_to_kappa(d2, p.wheelbase), branch_len, p.step)
                c_tail = clearance_along(tail, pts, p, field)
                t_free = free_length(c_tail, p.step)
                ratio = t_free / branch_len
                if ratio >= 1.0 and not (abs(d2) >= abs(tail_gentle[k])):
                    tail_gentle[k] = d2
                end = tail[min(len(tail) - 1, max(0, int(round(t_free / p.step)) - 1))]
                # 조향을 크게 주면 horizon 안에서 U 자로 말린다 (21° 로 1.8 m = 123°). 뒤를 향한 끝은 넓은 곳(움푹한 곳)을
                # 보고 트였다고 착각하니, 끝 방향이 max_end_heading_deg 를 넘으면 트인 거리를 주지 않는다 (12/7).
                ahead = ratio >= 1.0 and abs(end[2]) <= np.radians(p.max_end_heading_deg)
                end_free = probe_ahead(end, known, p) if ahead else 0.0
                along = np.concatenate([c_stem, c_tail[:max(1, int(t_free / p.step))]])
                capped = np.clip(along, 0.0, p.clear_cap)
                clear = (1.0 - p.clear_mean_ratio) * capped.min() + p.clear_mean_ratio * capped.mean()
                val = (p.w_clear * clear / p.clear_cap
                       + p.w_path * ratio
                       + p.w_end_free * end_free / p.free_cap
                       + p.w_progress * max(end[0], 0.0) / p.horizon)
                if goal is not None:
                    g = np.asarray(goal, dtype=float)
                    val += p.w_goal * (np.hypot(*g) - np.hypot(*(g - end[:2]))) / p.horizon
                if val > best:
                    best, best_path, best_free = val, np.vstack([stem, tail]), stem_free + t_free
                    tail_steers[k] = d2
        paths.append(best_path)
        free[k] = best_free
        if np.isfinite(best):
            scores[k] = best - p.w_smooth * abs(d1 - prev_steer) / steer_span

    if np.isfinite(scores).any():
        k = int(np.argmax(scores))
    else:  # 다 부딪힌다: 가장 멀리 가는 것
        k = int(np.argmax(free))
    steer = float(steers[k])
    valid = bool(free[k] >= p.min_free)
    tgt = arc(0.0, 0.0, 0.0, steer_to_kappa(steer, p.wheelbase), p.target_dist, p.target_dist)[-1, :2]
    return DwaResult(valid, steer, float(free[k]), clearance, tgt, steers, scores, paths, pts,
                     float(tail_steers[k]), float(p.horizon), float(stem_clears[k]),
                     float(tail_gentle[k]) if np.isfinite(tail_gentle[k]) else float(tail_steers[k]),
                     *stem_profiles[k])


def plan_dwa(ranges, angles, p, prev_steer=0.0, speed=None, extra_points=None, goal=None):
    """팀 local_planner 와 같은 꼴: (valid, xs, ys, clearance).

    xs, ys 는 목표점 하나. 고른 원호를 target_dist 만큼 간 점이라, pure pursuit 이 이 점을 따라가면
    고른 조향과 같은 곡률이 나온다. 막히면 valid=False, 빈 배열 (control 이 차를 세운다).
    """
    r = select(ranges, angles, p, prev_steer, speed, extra_points, goal)
    if not r.valid:
        return False, np.empty(0), np.empty(0), r.clearance
    return True, r.target[:1].copy(), r.target[1:2].copy(), r.clearance
