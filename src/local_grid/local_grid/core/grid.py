"""LiDAR 점과 카메라 테이프 점을 기억했다가 360° 가상 스캔(/scan_int)으로 만든다. rclpy import 금지.

왜 기억하나
    카메라는 앞 ±42°만 본다. 차가 지나간 테이프는 곧 시야 밖으로 나가는데, wall_follow 는
    차 옆(±90°)의 벽을 본다. 그래서 본 테이프를 odom 으로 따라가며 차 옆에 남겨 둔다.

좌표
    점은 odom 좌표(차가 출발한 곳 기준, 고정)로 저장한다. 내보낼 때만 지금 차 좌표로 옮긴다.
    "매 주기 격자를 odom 만큼 옮기기"와 같은 결과인데, 옮길 때마다 격자 크기로 반올림되는 오차가 쌓이지 않는다.
    pose = (x, y, yaw): odom 좌표에서의 base_link (후륜축) 위치. 차 좌표는 REP-103 (x 전방, y 왼쪽).

지우기
    본 지 max_age_s 가 지났거나 그 뒤로 max_travel_m 넘게 달렸으면 지운다. odom 오차가 쌓인 점과
    치워진 장애물이 남지 않게 하기 위해서다.
"""
from dataclasses import dataclass

import numpy as np

LIDAR = 1
TAPE = 2


@dataclass(frozen=True)
class LocalGridParams:
    """local_grid 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    odom_topic: str                 # 실차 /odom, 시뮬레이터 /ego_racecar/odom
    odom_reversed: bool             # /odom 속도 부호가 뒤집혀 있으면 true (11/24 bag). unmirror_pose 참고
    size_m: float                   # 격자 한 변 (m). 차가 가운데
    res_m: float                    # 칸 크기 (m)
    max_age_s: float                # 이보다 오래된 점은 지운다
    max_travel_m: float             # 본 뒤 이보다 많이 달렸으면 지운다
    lidar_memory: bool              # true: 지금 스캔에 값이 없는 각도(뒤 60° 사각, 드롭아웃)를 기억한 LiDAR 점으로 채운다
    tape_lidar_radius_m: float      # 테이프 덩어리의 가장 가까운 점 근처에 LiDAR 점이 있으면 서 있는 물체로 본다
    range_min: float                # LiDAR 에서 이보다 가까운 기억 점은 버린다 (차체, 시작 직후 엉뚱한 점)
    range_max: float                # /scan_int 의 range_max
    odom_max_speed_mps: float       # odom 이 이보다 빠르게 뛰면 리셋으로 보고 기억을 비운다 (odom·시뮬레이터 리셋)
    odom_history_s: float           # 카메라·LiDAR 시각의 위치를 찾으려고 기억하는 odom 길이
    camera_offset_window_s: float   # 카메라 시계 차이를 이 시간 동안의 최솟값으로 추정한다. StampAligner 참고
    lidar_timeout_s: float          # LiDAR 가 이만큼 끊기면 타이머로 /scan_int 를 낸다 (카메라만 있는 bag 재생용)
    fallback_rate_hz: float
    fallback_angle_inc_deg: float   # LiDAR 가 없을 때의 각도 간격. TEA 20 Hz 는 0.24°
    output_frame: str               # /scan_int 의 frame_id. /scan_filtered 와 같아야 한다


def to_world(points, pose):
    """차 좌표 (N, 2) → odom 좌표."""
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    return np.column_stack([x + c * points[:, 0] - s * points[:, 1],
                            y + s * points[:, 0] + c * points[:, 1]])


def to_car(points, pose):
    """odom 좌표 (N, 2) → 차 좌표. to_world 의 역."""
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    dx, dy = points[:, 0] - x, points[:, 1] - y
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy])


def unmirror_pose(pose):
    """속도 부호가 뒤집힌 odom 의 위치를 되돌린다.

    vesc_to_odom 은 x += v·cos(yaw)·dt, yaw += v·tan(δ)/L·dt 로 적분한다. v 의 부호만 뒤집히면
    yaw → −yaw, x → −x, y → y 가 된다 (y축에 대한 거울상). 11/24 bag 은 앞으로 갔는데 x 가 줄었다.
    컨트롤 담당이 부호를 고치면(TODO/week13_CONTROL.md 1절) odom_reversed 를 false 로 돌린다.
    """
    x, y, yaw = pose
    return np.array([-x, y, -yaw])


class OdomHistory:
    """odom 위치의 짧은 기록. 센서 시각의 위치를 보간해서 찾는다.

    카메라 영상은 처리하는 동안 차가 움직인다 (영상 나이 × 속도). 영상 시각의 위치로 점을
    odom 좌표에 놓으면 이 움직임이 저절로 보정된다.
    """

    def __init__(self, keep_s):
        self.keep_s = keep_s
        self.t = np.empty(0)
        self.poses = np.empty((0, 3))
        self.travel = np.empty(0)   # 처음부터 달린 거리 (m)

    def add(self, t, pose):
        pose = np.asarray(pose, dtype=float)
        step = 0.0 if self.t.size == 0 else float(np.hypot(*(pose[:2] - self.poses[-1, :2])))
        last_travel = self.travel[-1] if self.travel.size else 0.0
        self.t = np.append(self.t, t)
        self.poses = np.vstack([self.poses, pose])
        self.travel = np.append(self.travel, last_travel + step)
        keep = self.t >= t - self.keep_s
        keep[-1] = True
        self.t, self.poses, self.travel = self.t[keep], self.poses[keep], self.travel[keep]

    def empty(self):
        return self.t.size == 0

    def latest(self):
        return self.t[-1], self.poses[-1], self.travel[-1]

    def at(self, t):
        """시각 t 의 (pose, travel). 기록 밖이면 가장 가까운 끝 값을 쓴다."""
        if self.t.size == 1:
            return self.poses[0], self.travel[0]
        yaw = np.unwrap(self.poses[:, 2])
        pose = np.array([np.interp(t, self.t, self.poses[:, 0]),
                         np.interp(t, self.t, self.poses[:, 1]),
                         np.interp(t, self.t, yaw)])
        return pose, float(np.interp(t, self.t, self.travel))


class StampAligner:
    """다른 시계로 찍힌 영상 시각을 우리 시계로 옮긴다.

    11/24 bag 의 카메라 header.stamp 는 기록 시각보다 2.477 s 이르게 일정했다 (adjust_timestamp: true 가
    카메라 시계 차이를 잘못 추정한 것으로 보인다). 그대로 쓰면 모든 테이프가 2.5초 묵은 것이 되어 곧바로 지워진다.

    (도착 시각 − stamp) = 시계 차이 + 전송·처리 지연 이다. 최근 window_s 동안의 최솟값을 시계 차이로 보고
    capture = stamp + 최솟값 으로 쓴다. 최소 지연(수 ms)만큼 늦게 잡히지만, 프레임마다 다른 큐 지연은
    stamp 에 그대로 남아 있어 보정된다. 시계가 이미 맞으면 최솟값이 0 근처라 거의 그대로다.
    """

    def __init__(self, window_s):
        self.window_s = window_s
        self.arrivals = np.empty(0)
        self.diffs = np.empty(0)

    def capture_time(self, stamp, arrival):
        keep = self.arrivals >= arrival - self.window_s
        self.arrivals = np.append(self.arrivals[keep], arrival)
        self.diffs = np.append(self.diffs[keep], arrival - stamp)
        return stamp + float(self.diffs.min())


class PointMemory:
    """odom 좌표의 점 기억. 같은 칸에는 가장 최근 점 하나만 남긴다."""

    def __init__(self, res):
        self.res = res
        self.xy = np.empty((0, 2))
        self.t = np.empty(0)
        self.travel = np.empty(0)
        self.kind = np.empty(0, dtype=int)

    def add(self, world_xy, kind, t, travel):
        world_xy = np.asarray(world_xy, dtype=float).reshape(-1, 2)
        n = len(world_xy)
        self.xy = np.vstack([self.xy, world_xy])
        self.t = np.append(self.t, np.full(n, t))
        self.travel = np.append(self.travel, np.full(n, travel))
        self.kind = np.append(self.kind, np.full(n, kind))
        self._dedupe()

    def forget(self, now, travel_now, max_age_s, max_travel_m, center, half_size):
        """오래됐거나, 본 뒤 많이 달렸거나, 격자 밖으로 나간 점을 지운다."""
        keep = ((now - self.t <= max_age_s) & (travel_now - self.travel <= max_travel_m)
                & np.all(np.abs(self.xy - np.asarray(center)[:2]) <= half_size * np.sqrt(2), axis=1))
        self._select(keep)

    def _dedupe(self):
        cells = np.floor(self.xy / self.res).astype(np.int64)
        keys = np.column_stack([cells, self.kind])
        order = np.argsort(-self.t, kind='stable')         # 최근 것부터
        _, first = np.unique(keys[order], axis=0, return_index=True)
        self._select(np.sort(order[first]))

    def _select(self, idx):
        self.xy, self.t, self.travel, self.kind = (
            self.xy[idx], self.t[idx], self.travel[idx], self.kind[idx])


def drop_lidar_backed(tape_xy, blob_ids, lidar_xy, radius):
    """서 있는 노란 물체의 덩어리를 통째로 지운다.

    IPM은 서 있는 물체를 바닥에 눕혀 그린다. 그 덩어리의 가장 가까운 끝은 물체의 밑동이고,
    LiDAR 는 같은 자리를 맞힌다. 바닥의 테이프에는 LiDAR 가 맞지 않는다.

    Args:
        tape_xy: (N, 2) 차 좌표의 테이프 점
        blob_ids: (N,) 덩어리 번호 (core/tape.py)
        lidar_xy: (M, 2) 같은 좌표의 LiDAR 점
        radius: m

    Returns:
        (N,) bool, 남길 점
    """
    keep = np.ones(len(tape_xy), dtype=bool)
    if len(tape_xy) == 0 or len(lidar_xy) == 0:
        return keep
    dist_to_car = np.hypot(tape_xy[:, 0], tape_xy[:, 1])
    for blob in np.unique(blob_ids):
        members = np.flatnonzero(blob_ids == blob)
        base = tape_xy[members[np.argmin(dist_to_car[members])]]
        if np.min(np.hypot(*(lidar_xy - base).T)) <= radius:
            keep[members] = False
    return keep


def scan_points(ranges, angles, origin):
    """스캔 → 차 좌표 점 (유효 빔만). origin = 차 좌표에서 LiDAR 위치 (x, y)."""
    valid = np.isfinite(ranges)
    r, a = ranges[valid], angles[valid]
    return np.column_stack([origin[0] + r * np.cos(a), origin[1] + r * np.sin(a)])


def polar_ranges(points, origin, angle_min, angle_inc, n, cell, range_min, range_max):
    """점들을 origin 에서 본 스캔으로 바꾼다. 각도 칸마다 가장 가까운 거리. 빈 칸은 NaN.

    빔마다 광선을 쏘는 대신 점마다 칸을 찾는다. 결과는 같고 훨씬 빠르다.
    점 하나는 크기 cell 의 칸이라서, 가까운 점일수록 넓은 각도를 가린다 (±atan(cell/2 / r)).
    그래야 띄엄띄엄 찍힌 테이프 점 사이로 빔이 새어 나가지 않는다.
    range_min 보다 가까운 점은 버린다. LiDAR 바로 위의 점 하나가 ±70° 를 1 cm 벽으로 덮기 때문이다.
    """
    out = np.full(n, np.inf)
    if len(points):
        d = np.asarray(points, dtype=float) - np.asarray(origin)[:2]
        r = np.hypot(d[:, 0], d[:, 1])
        ok = (r >= range_min) & (r <= range_max)
        r, a = r[ok], np.arctan2(d[ok, 1], d[ok, 0])
        center = np.round((a - angle_min) / angle_inc).astype(int)
        spread = np.ceil(np.arctan2(cell / 2.0, r) / angle_inc).astype(int)
        for offset in range(-int(spread.max(initial=0)), int(spread.max(initial=0)) + 1):
            sel = spread >= abs(offset)
            np.minimum.at(out, (center[sel] + offset) % n, r[sel])
    out[~np.isfinite(out)] = np.nan
    return out


def to_angle_grid(ranges, angles, angle_min, angle_inc, n):
    """다른 각도 배열의 스캔을 (angle_min, angle_inc, n) 칸으로 옮긴다. 빈 칸은 NaN."""
    out = np.full(n, np.inf)
    valid = np.isfinite(ranges)
    idx = np.round((np.asarray(angles)[valid] - angle_min) / angle_inc).astype(int) % n
    np.minimum.at(out, idx, np.asarray(ranges)[valid])
    out[~np.isfinite(out)] = np.nan
    return out


def merge_scan(lidar_now, lidar_memory, tape):
    """같은 각도 칸의 세 스캔을 합친다.

    - LiDAR: 지금 스캔에 값이 있으면 그것을 쓰고, 없을 때만 기억한 점을 쓴다.
      (기억한 점은 odom 오차만큼 어긋나 있을 수 있다. 지금 본 것이 항상 더 정확하다.)
    - 테이프: 항상 더한다. 둘 중 가까운 것이 벽이다.
    """
    lidar = np.where(np.isfinite(lidar_now), lidar_now, lidar_memory)
    return np.fmin(lidar, tape)


def occupancy(points, kinds, size_m, res):
    """차 좌표 점 → 차 가운데 격자 (행 = y, 열 = x, OccupancyGrid 순서). 테이프 100, LiDAR 50, 빈 칸 0."""
    n = int(round(size_m / res))
    grid = np.zeros((n, n), dtype=np.int8)
    if len(points):
        cells = np.floor((np.asarray(points) + size_m / 2.0) / res).astype(int)
        inside = np.all((cells >= 0) & (cells < n), axis=1)
        for kind, value in ((LIDAR, 50), (TAPE, 100)):
            sel = inside & (np.asarray(kinds) == kind)
            grid[cells[sel, 1], cells[sel, 0]] = value
    return grid


class LocalGrid:
    """노드가 쓰는 묶음. 센서 콜백에서 add_*, 내보낼 때 scan() 을 부른다."""

    def __init__(self, p, laser_xy):
        self.p = p
        self.laser_xy = np.asarray(laser_xy, dtype=float)
        self.odom = OdomHistory(p.odom_history_s)
        self.memory = PointMemory(p.res_m)
        self.camera_clock = StampAligner(p.camera_offset_window_s)
        self.last_lidar = np.empty((0, 2))   # 차 좌표. 테이프 덩어리 거르기에 쓴다

    def add_odom(self, t, pose):
        pose = unmirror_pose(pose) if self.p.odom_reversed else np.asarray(pose, dtype=float)
        if not self.odom.empty() and self._jumped(t, pose):
            # odom 이 리셋됐다. 예전 좌표의 점은 지금 좌표로 옮길 수 없으니 버린다.
            self.odom = OdomHistory(self.p.odom_history_s)
            self.memory = PointMemory(self.p.res_m)
        self.odom.add(t, pose)

    def _jumped(self, t, pose):
        last_t, last_pose, _ = self.odom.latest()
        step = np.hypot(*(pose[:2] - last_pose[:2]))
        return step > self.p.odom_max_speed_mps * max(t - last_t, 0.0) + self.p.res_m

    def pose_at(self, t):
        """(pose, travel). odom 이 아직 없으면 제자리에 서 있다고 본다."""
        if self.odom.empty():
            return np.zeros(3), 0.0
        return self.odom.at(t)

    def add_lidar(self, ranges, angles, t):
        points = scan_points(ranges, angles, self.laser_xy)
        self.last_lidar = points
        pose, travel = self.pose_at(t)
        self.memory.add(to_world(points, pose), LIDAR, t, travel)

    def add_tape(self, points, blob_ids, stamp, arrival):
        """테이프 점. stamp 는 영상 header.stamp (카메라 시계), arrival 은 받은 시각 (우리 시계)."""
        t = self.camera_clock.capture_time(stamp, arrival)
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        blob_ids = np.asarray(blob_ids)
        keep = drop_lidar_backed(points, blob_ids, self.last_lidar, self.p.tape_lidar_radius_m)
        pose, travel = self.pose_at(t)
        self.memory.add(to_world(points[keep], pose), TAPE, t, travel)

    def scan(self, now, lidar_ranges, lidar_angles, angle_min, angle_inc, n):
        """지금 시각의 /scan_int. lidar_ranges 가 None 이면 기억만으로 만든다."""
        p = self.p
        pose, travel = self.pose_at(now)
        self.memory.forget(now, travel, p.max_age_s, p.max_travel_m, pose, p.size_m / 2.0)
        car = to_car(self.memory.xy, pose)
        inside = np.all(np.abs(car) <= p.size_m / 2.0, axis=1)
        polar = {kind: polar_ranges(car[inside & (self.memory.kind == kind)], self.laser_xy,
                                    angle_min, angle_inc, n, p.res_m, p.range_min, p.range_max)
                 for kind in (LIDAR, TAPE)}
        now_scan = (np.full(n, np.nan) if lidar_ranges is None else
                    to_angle_grid(lidar_ranges, lidar_angles, angle_min, angle_inc, n))
        memory = polar[LIDAR] if p.lidar_memory else np.full(n, np.nan)
        return merge_scan(now_scan, memory, polar[TAPE])

    def grid(self, now):
        """디버그용 격자 (OccupancyGrid 데이터)."""
        pose, _ = self.pose_at(now)
        return occupancy(to_car(self.memory.xy, pose), self.memory.kind, self.p.size_m, self.p.res_m)
