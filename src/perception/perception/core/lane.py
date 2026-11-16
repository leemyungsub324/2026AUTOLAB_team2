"""고전 차선 검출: BEV → 노란 테이프 마스크 → 중심선 → waypoint. rclpy import 금지. (담당: 카메라)

IRCV 3주차의 자동 라벨러(`camsim/real.py` 의 lane_mask, group_lanes, centerline_points,
waypoint_along)와 같은 일을 한다. 이 함수들은 두 곳에서 똑같이 쓰인다.
- 학습 데이터의 라벨을 만들 때 (training/)
- 주행 중 백업 경로와 LANE 모드 진입 판정 (lane_detector 노드)

입력 BEV는 lane_detector 노드가 core/camera.py 로 만들어 준다.
- (H, W, 3) BGR uint8. 위쪽 = 전방, 왼쪽 = 차 왼쪽. 카메라가 못 보는 곳은 검정(0).
- 픽셀 ↔ 지면 좌표는 core/camera.py 의 grid_to_ground, ground_to_grid 로 바꾼다.
  좌표는 후륜축 기준이고 x 전방, y 왼쪽 + (m).
"""
from dataclasses import dataclass
from typing import List


@dataclass(frozen=True)
class LaneParams:
    """lane_detector 노드 파라미터. 값은 bringup/config/*.yaml 에 있다."""

    calib_file: str                # ost.yaml 경로. launch가 bringup/config/ost.yaml 로 덮어쓴다
    cam_height_m: float            # 지면에서 렌즈 중심까지 (m)
    cam_pitch_deg: float           # 아래로 숙인 각도 (도)
    cam_x_m: float                 # 후륜축에서 렌즈 중심까지의 전방 거리 (m)
    bev_x_range_m: List[float]     # BEV가 덮는 전방 범위 [min, max] (m)
    bev_y_range_m: List[float]     # BEV가 덮는 좌우 범위 [min, max] (m). 왼쪽 +
    bev_res_m: float               # BEV 한 픽셀의 크기 (m)
    hsv_low: List[int]             # 노란색 하한 [H, S, V]. OpenCV의 H는 0~179
    hsv_high: List[int]            # 노란색 상한 [H, S, V]
    min_pixels: int                # 한 선으로 인정할 최소 픽셀 수
    lane_width_m: float            # 좌우 테이프 중심 사이의 거리 (m). 트랙에서 실측
    waypoint_dists_m: List[float]  # waypoint 를 찍을 전방 거리들 (m). 오름차순


def lane_mask(bev, params):
    """BEV에서 노란 테이프를 찾아 이진 마스크로 만든다. (담당: 카메라)

    방법
    1. BGR → HSV 후 cv2.inRange(hsv_low, hsv_high).
    2. 필요하면 cv2.morphologyEx 로 잡음을 지운다.

    Args:
        bev: (H, W, 3) BGR uint8
        params: LaneParams

    Returns:
        (H, W) uint8 배열. 테이프는 255, 나머지는 0. 입력과 크기가 같다.
    """
    raise NotImplementedError('lane_mask: 카메라 담당 구현 필요')


def lane_waypoints(mask, params):
    """마스크에서 차선 중심선 위의 waypoint 를 구한다. (담당: 카메라)

    방법 (수업 real.py 의 label_frame 과 같은 순서)
    1. 마스크 픽셀을 지면 좌표로 바꾼다. (grid_to_ground)
    2. 픽셀을 선으로 묶는다. 최대 두 개(왼쪽, 오른쪽). min_pixels 미만인 묶음은 버린다.
    3. 각 선을 y = f(x) 다항식으로 맞춘다. (전방 길이가 짧으면 1차, 길면 2차)
    4. 중심선을 만든다.
       - 두 선이 다 보이면 두 선의 가운데.
       - 한 선만 보이면 그 선에서 lane_width_m / 2 만큼 차선 안쪽으로 옮긴다.
         왼쪽 선인지 오른쪽 선인지는 선이 차의 어느 쪽(y 부호)에 있는지로 정한다.
    5. waypoint_dists_m 의 각 거리 d 에 대해, 중심선에서 후륜축(원점)에 가장 가까운 점부터
       호길이 d 만큼 앞의 점을 고른다. (수업 waypoint_along 과 같은 정의)

    Args:
        mask: lane_mask 의 결과
        params: LaneParams

    Returns:
        (xs, ys, valid, num_lines)
        xs, ys: waypoint_dists_m 과 길이가 같은 배열 (m). 가까운 점부터. 왼쪽이 y + 이다.
        valid: bool, 선을 하나라도 찾았는가
        num_lines: int, 0, 1, 2. 0이면 valid=False 이고 xs, ys 는 빈 배열
    """
    raise NotImplementedError('lane_waypoints: 카메라 담당 구현 필요')
