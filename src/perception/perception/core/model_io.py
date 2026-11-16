"""waypoint 모델의 입력과 출력 변환. rclpy import 금지. (총괄, 구현 완료)

모델은 BEV 한 장을 받아 waypoint N개의 (x, y)를 낸다. 추론 자체(onnxruntime)는
lane_model 노드가 하고, 여기에는 숫자를 바꾸는 순수 함수만 둔다.
"""
from dataclasses import dataclass
from typing import List

import numpy as np


@dataclass(frozen=True)
class WaypointModelParams:
    """lane_model 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    model_dir: str           # model.onnx 와 meta.json 이 든 폴더. launch 인자로 덮어쓴다
    providers: List[str]     # onnxruntime 실행 장치. 앞에서부터 쓸 수 있는 것을 고른다
    trt_fp16: bool           # TensorRT 로 돌 때 FP16 을 쓴다 (IRCV 2주차: 정확도 같고 3배 빠름)
    max_dist_ratio: float    # waypoint 가 목표 거리의 이 배수보다 멀면 믿지 않는다


def bev_to_input(bev):
    """BEV (H, W, 3) BGR uint8 → 모델 입력 (1, 3, H, W) float32, 값 0~1.

    평균과 표준편차 정규화는 모델 안에 들어 있다. (수업 WaypointNet 과 같다)
    """
    chw = np.asarray(bev).transpose(2, 0, 1)[None]
    return np.ascontiguousarray(chw, dtype=np.float32) / 255.0


def output_to_waypoints(output, dists_m, norm_m, max_dist_ratio):
    """모델 출력을 waypoint 로 바꾸고 믿을 만한지 본다.

    Args:
        output: 길이 2N 의 배열. [x1, y1, x2, y2, ...] 순서이고 norm_m 으로 나눈 값이다.
        dists_m: 각 waypoint 의 목표 거리 (m). 길이 N.
        norm_m: 학습 때 타깃을 나눈 값 (m)
        max_dist_ratio: 후륜축에서의 거리가 목표 거리의 이 배수를 넘으면 믿지 않는다

    Returns:
        (xs, ys, valid): xs, ys 는 길이 N 의 배열 (m). 아래 중 하나면 valid=False.
        - 출력 개수가 2N 이 아니다.
        - NaN 이나 inf 가 있다.
        - 차 뒤(x <= 0)를 가리키는 점이 있다.
        - 목표 거리의 max_dist_ratio 배보다 먼 점이 있다. (차선이 아닌 것을 본 것)
    """
    output = np.asarray(output, dtype=float).ravel()
    dists = np.asarray(dists_m, dtype=float)
    if output.size != 2 * dists.size:
        return np.zeros(0), np.zeros(0), False
    xs, ys = output[0::2] * norm_m, output[1::2] * norm_m
    valid = bool(
        np.all(np.isfinite(output))
        and np.all(xs > 0.0)
        and np.all(np.hypot(xs, ys) <= max_dist_ratio * dists))
    return xs, ys, valid
