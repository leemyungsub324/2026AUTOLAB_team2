"""카메라 차선 검출 순수 함수. rclpy import 금지. numpy, OpenCV만 사용. (담당: 팀원 C)

입력 이미지는 lane_detector 노드가 맞춰 준다.
- 컬러 카메라: (H, W, 3) BGR uint8
- 모노 카메라: (H, W) uint8
"""
from dataclasses import dataclass

from typing import List


@dataclass(frozen=True)
class LaneParams:
    """lane_detector 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    hsv_low: List[int]     # 노란색 하한 [H, S, V]. OpenCV의 H는 0~179
    hsv_high: List[int]    # 노란색 상한 [H, S, V]
    mono_threshold: int    # 모노 카메라일 때의 밝기 임계값 (0~255)
    roi_top_ratio: float   # 이 비율 위쪽은 버린다. 0.5면 아래 절반만 사용
    min_pixels: int        # 한 선으로 인정할 최소 픽셀 수
    lane_width_m: float    # 실제 차선 폭 (m). 트랙에서 실측
    lane_width_px: float   # 화면에서의 차선 폭 (px). 카메라 장착 후 실측


def lane_mask(img, params):
    """노란 테이프를 찾아 이진 마스크로 만든다. (담당: 팀원 C)

    방법
    1. 컬러(img.ndim == 3)면 BGR → HSV 후 cv2.inRange(hsv_low, hsv_high).
       모노(img.ndim == 2)면 img >= mono_threshold.
    2. 위쪽 roi_top_ratio 영역을 0으로 지운다.
    3. 필요하면 cv2.morphologyEx 로 잡음을 지운다.

    Args:
        img: (H, W, 3) BGR 또는 (H, W) 모노 uint8
        params: LaneParams

    Returns:
        (H, W) uint8 배열. 테이프는 255, 나머지는 0. 입력과 크기가 같다.
    """
    raise NotImplementedError('lane_mask: 팀원 C 구현 필요')


def lane_error(mask, params):
    """마스크에서 차선 중심 대비 오차를 구한다. (담당: 팀원 C)

    방법 (히스토그램 또는 슬라이딩 윈도)
    1. 화면 중앙을 기준으로 왼쪽/오른쪽 선을 찾는다.
       픽셀이 min_pixels 미만인 쪽은 없는 선으로 친다.
    2. 두 선이 다 보이면 중심선 = 두 선의 가운데.
       한 선만 보이면 그 선에서 lane_width_px / 2 만큼 오프셋한다.
    3. lateral_error: (차선 중심 x − 화면 중앙 x) × (lane_width_m / lane_width_px)
       차가 차선 중심보다 왼쪽에 있으면 차선 중심이 화면 오른쪽에 보이므로 + 이다.
    4. heading_error: 중심선의 위쪽 끝이 아래쪽 끝보다 오른쪽으로 기울면 + 이다.
       (차가 반시계로 돌아 있으면 화면 속 차선은 오른쪽으로 기운다.)

    부호는 msgs/LaneState.msg 의 약속이다. 왼쪽 +, 반시계 +.

    Args:
        mask: lane_mask 의 결과
        params: LaneParams

    Returns:
        (lateral_error, heading_error, valid, num_lines)
        lateral_error: float, m
        heading_error: float, rad
        valid: bool, 선을 하나라도 찾았는가
        num_lines: int, 0, 1, 2. 0이면 valid=False, 두 오차는 0.0
    """
    raise NotImplementedError('lane_error: 팀원 C 구현 필요')
