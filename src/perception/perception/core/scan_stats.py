"""rosbag 스캔 묶음의 통계. TEA의 특성(끊김, 잡음, 잘린 시야)을 수치로 본다. rclpy import 금지. (총괄)"""
import numpy as np


def valid_span_deg(ranges, angles):
    """유효 빔이 하나라도 있었던 각도의 범위 (도). 스캔 끝이 잘렸는지 볼 때 쓴다.

    Args:
        ranges: (T, N) 배열. 스캔 T개, 무효는 NaN.
        angles: (N,) 배열 (rad)

    Returns:
        (min_deg, max_deg). 유효 빔이 전혀 없으면 (nan, nan).
    """
    seen = np.any(np.isfinite(ranges), axis=0)
    if not np.any(seen):
        return np.nan, np.nan
    degrees = np.degrees(angles[seen])
    return float(degrees.min()), float(degrees.max())


def sector_stats(ranges, angles, sector_deg):
    """각도 구간별 유효 비율, 거리 중앙값, 시간에 따른 잡음을 구한다.

    잡음은 빔마다 거리의 시간 표준편차를 구해 구간 안에서 중앙값을 낸 값이다.
    차를 세워 두고 뜬 bag 에서만 의미가 있다.

    Args:
        ranges: (T, N) 배열. 스캔 T개, 무효는 NaN.
        angles: (N,) 배열 (rad)
        sector_deg: 구간 폭 (도)

    Returns:
        list[dict]: 구간마다 start_deg, end_deg, valid_ratio, median_m, noise_m.
        유효 빔이 없는 구간의 median_m, noise_m 은 nan.
    """
    degrees = np.round(np.degrees(angles), 6)  # rad ↔ 도 변환 오차로 구간 경계가 흔들리지 않게
    start = np.floor(degrees.min() / sector_deg) * sector_deg
    rows = []
    with np.errstate(invalid='ignore'):
        while start < degrees.max():
            in_sector = (degrees >= start) & (degrees < start + sector_deg)
            if np.any(in_sector):
                part = ranges[:, in_sector]
                valid = np.isfinite(part)
                enough = valid.sum(axis=0) >= 2
                noise = np.nanstd(part[:, enough], axis=0) if np.any(enough) else np.array([])
                rows.append({
                    'start_deg': float(start),
                    'end_deg': float(start + sector_deg),
                    'valid_ratio': float(valid.mean()),
                    'median_m': float(np.median(part[valid])) if valid.any() else np.nan,
                    'noise_m': float(np.median(noise)) if noise.size else np.nan,
                })
            start += sector_deg
    return rows
