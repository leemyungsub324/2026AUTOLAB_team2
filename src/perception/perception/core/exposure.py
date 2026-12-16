"""노출 제어 알고리즘. 영상의 바닥 밝기를 재서 다음 노출 시간을 정한다 (ROS 없음).

왜 필요한가: 노출·게인을 고정하면(camera.yaml) 조명이 바뀔 때 노란 테이프가 어둡게 묻히거나 하얗게 뭉개져
lane_mask 의 HSV 범위를 벗어난다. 자동 노출을 그냥 켜면 어두운 곳에서 밝은 곳으로 넘어갈 때 값이 출렁여
임계값이 같이 흔들린다. 그래서 노출만 천천히, 좁은 범위 안에서만 바꾼다.

장면 밝기 = 바닥 영역(roi_rows)에서 밝기(V = B, G, R 중 최댓값) 의 percentile 번째 값.
테이프와 밝은 바닥이 이 상위 백분위에 들어가므로, 이 값이 255 에 붙으면 뭉개지는 중이고
target_v 보다 낮으면 어둡다는 뜻이다.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ExposureParams:
    roi_rows: list            # [위, 아래]. 영상 높이에 대한 비율 (0 ~ 1). 이 가로줄 사이만 본다 (바닥)
    percentile: float         # 이 백분위(0 ~ 100)의 밝기를 장면 밝기로 쓴다
    target_v: float           # 목표 장면 밝기 (0 ~ 255)
    deadband: float           # 장면 밝기가 target_v 의 ±이 비율 안이면 노출을 바꾸지 않는다
    max_step: float           # 한 번에 노출을 바꾸는 최대 비율 (0.1 이면 ±10 %)
    min_exposure_us: float
    max_exposure_us: float


def _check(params):
    top, bottom = params.roi_rows
    if not 0.0 <= top < bottom <= 1.0:
        raise ValueError(f'roi_rows 는 0 <= 위 < 아래 <= 1 이어야 한다: {params.roi_rows!r}')
    if not 0.0 < params.min_exposure_us < params.max_exposure_us:
        raise ValueError('노출 범위는 0 < min_exposure_us < max_exposure_us 이어야 한다')
    if params.target_v <= 0.0 or params.max_step <= 0.0 or params.max_step >= 1.0:
        raise ValueError('target_v 는 0 보다 크고 max_step 은 0 과 1 사이여야 한다')


def scene_brightness(img_bgr, params):
    """BGR 영상 한 장의 바닥 영역 밝기(0 ~ 255)를 돌려준다."""
    _check(params)
    top, bottom = params.roi_rows
    height = img_bgr.shape[0]
    rows = img_bgr[int(round(top * height)):int(round(bottom * height))]
    if rows.size == 0:
        raise ValueError('roi_rows 가 영상에서 빈 영역이다')
    return float(np.percentile(rows.max(axis=2), params.percentile))


def next_exposure(brightness, exposure_us, params):
    """장면 밝기와 현재 노출 시간(µs)으로 다음 노출 시간을 정한다.

    - 밝기가 target_v 의 ±deadband 안이면 그대로 둔다 (잔떨림 방지).
    - 아니면 target_v / brightness 만큼 곱하되, 한 번에 ±max_step 까지만 바꾼다 (출렁임 방지).
    - 결과는 [min_exposure_us, max_exposure_us] 안으로 자른다.
    밝기가 0 이면 완전히 어두운 것이므로 최대 폭으로 올린다.
    """
    _check(params)
    exposure_us = float(np.clip(exposure_us, params.min_exposure_us, params.max_exposure_us))
    if brightness > 0.0 and abs(brightness / params.target_v - 1.0) <= params.deadband:
        return exposure_us
    ratio = params.target_v / brightness if brightness > 0.0 else 1.0 + params.max_step
    ratio = float(np.clip(ratio, 1.0 - params.max_step, 1.0 + params.max_step))
    return float(np.clip(exposure_us * ratio, params.min_exposure_us, params.max_exposure_us))
