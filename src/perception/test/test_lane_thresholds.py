"""safe.yaml 의 HSV 범위가 실제 트랙 색을 가르는지 본다.

색은 2026-12-01 bag(1201_2018~2024) 카메라 BEV 에서 잰 중앙값이다.
- 어두운 바닥 위 노란 테이프: H 26~27, S 77~114, V 43~57 (밝은 곳은 V 120 이상)
- 갈색 덕트 주름: H 21~25, S 67~83, V 48~58. 테이프와 겹쳐서 경계 근처는 HSV 로 못 가른다.
- 흰 바닥 위 덕트 테두리: H 12~16
"""
import pathlib

import cv2
import numpy as np
import pytest
import yaml

from perception.core.lane import LaneParams, lane_mask

SAFE_YAML = pathlib.Path(__file__).parents[2] / 'bringup' / 'config' / 'safe.yaml'


def safe_params():
    with open(SAFE_YAML) as f:
        values = yaml.safe_load(f)['lane_detector']['ros__parameters']
    # lane_detector 절에는 테이프 점 파라미터(TapeParams)도 같이 있다. 차선 것만 고른다.
    return LaneParams(**{k: values[k] for k in LaneParams.__dataclass_fields__})


def passes(hsv):
    """HSV 한 색으로 칠한 작은 BEV 를 lane_mask 에 넣어 테이프로 보는지 돌려준다."""
    patch = np.full((10, 10, 3), hsv, dtype=np.uint8)
    bev = cv2.cvtColor(patch, cv2.COLOR_HSV2BGR)
    return bool(lane_mask(bev, safe_params()).mean() > 127)


@pytest.mark.parametrize('hsv', [
    (27, 114, 57),   # 어두운 바닥의 테이프 (예전 [20, 80, 80] 에서는 V 때문에 탈락)
    (26, 91, 55),
    (28, 150, 200),  # 밝은 곳의 테이프
])
def test_tape_passes(hsv):
    assert passes(hsv)


@pytest.mark.parametrize('hsv', [
    (14, 110, 150),  # 덕트 테두리
    (21, 80, 55),    # 갈색 덕트 주름 (중앙값)
    (0, 0, 255),     # 포화된 흰 바닥
    (100, 20, 30),   # 어두운 바닥
    (28, 30, 120),   # 채도가 낮은 회색빛 반사
])
def test_non_tape_is_rejected(hsv):
    assert not passes(hsv)
