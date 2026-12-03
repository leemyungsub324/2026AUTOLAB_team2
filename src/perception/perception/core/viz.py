"""실차 확인용 화면 그리기. rclpy import 금지. (도구: tools/lane_viewer)

카메라 원본, BEV, 노란 테이프 마스크, 고전 waypoint, 모델 waypoint 를 한 장에 그린다.
주행에는 쓰지 않는다. 사람이 보고 "카메라가 들어오는가, 차선을 잡는가, 모델이 맞는가"를 판단하는 용도다.

색 약속 (BGR)
- 자홍: HSV 로 잡힌 노란 테이프 픽셀 (lane_mask 결과)
- 초록: 고전 검출 waypoint (/lane_state)
- 하늘: 모델 waypoint (/lane_waypoints_model)
- 회색 세로선: 차 중심 (y = 0)
"""
import cv2
import numpy as np

from .camera import ground_to_grid

MASK_BGR = (255, 0, 255)
CLASSIC_BGR = (0, 255, 0)
MODEL_BGR = (255, 255, 0)
CENTER_BGR = (90, 90, 90)
TEXT_BGR = (255, 255, 255)
WARN_BGR = (0, 0, 255)


def overlay_waypoints(bev, xs, ys, color, grid, radius=4):
    """BEV 위에 waypoint 를 점과 선으로 그린다. 화면 밖 점은 선만 이어진다.

    Args:
        bev: (H, W, 3) BGR uint8. 이 배열에 직접 그린다.
        xs, ys: waypoint (m). 후륜축 기준 x 전방, y 왼쪽 +. 비어 있으면 아무것도 그리지 않는다.
        color: BGR
        grid: (x_range_m, y_range_m, res_m) BEV 규격

    Returns:
        (N, 2) int 배열. 각 점의 BEV 픽셀 [u, v] (열, 행)
    """
    if len(xs) == 0:
        return np.zeros((0, 2), dtype=int)
    pixels = np.rint(ground_to_grid(np.column_stack([xs, ys]), *grid) - 0.5).astype(int)
    cv2.polylines(bev, [pixels.reshape(-1, 1, 2).astype(np.int32)], False, color, 1, cv2.LINE_AA)
    for u, v in pixels:
        cv2.circle(bev, (int(u), int(v)), radius, color, -1, cv2.LINE_AA)
    return pixels


def draw_lane_view(raw, bev, mask, classic, model, lines, grid, raw_width=480):
    """확인 화면 한 장을 만든다. 왼쪽 원본, 가운데 BEV+waypoint, 오른쪽 아래로 상태 글자.

    Args:
        raw: (h, w, 3) BGR 카메라 원본 또는 None (아직 안 들어옴)
        bev: (H, W, 3) BGR BEV 또는 None
        mask: (H, W) uint8 테이프 마스크 또는 None. bev 와 크기가 같아야 한다
        classic: (xs, ys) 또는 None. 고전 검출 waypoint
        model: (xs, ys) 또는 None. 모델 waypoint
        lines: 상태 글자 목록. (글자, 경고 여부) 튜플
        grid: (x_range_m, y_range_m, res_m)
        raw_width: 원본을 줄일 가로 크기 (px)

    Returns:
        (H, W_total, 3) BGR uint8 한 장. 입력 배열은 바꾸지 않는다.
    """
    x_range, y_range, res = grid
    bev_h = int(round((x_range[1] - x_range[0]) / res))
    bev_w = int(round((y_range[1] - y_range[0]) / res))

    if raw is None:
        left = np.zeros((bev_h, raw_width, 3), np.uint8)
        cv2.putText(left, 'NO CAMERA', (raw_width // 2 - 80, bev_h // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, WARN_BGR, 2, cv2.LINE_AA)
    else:
        h = int(round(raw.shape[0] * raw_width / raw.shape[1]))
        left = np.zeros((max(bev_h, h), raw_width, 3), np.uint8)
        left[:h] = cv2.resize(raw, (raw_width, h))

    if bev is None:
        view = np.zeros((bev_h, bev_w, 3), np.uint8)
        cv2.putText(view, 'NO BEV', (bev_w // 2 - 50, bev_h // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, WARN_BGR, 2, cv2.LINE_AA)
    else:
        view = np.array(bev, dtype=np.uint8, copy=True)
        if mask is not None:
            hit = np.asarray(mask) > 0
            view[hit] = (0.4 * view[hit] + 0.6 * np.array(MASK_BGR)).astype(np.uint8)
        center_u = int(round(y_range[1] / res - 0.5))
        cv2.line(view, (center_u, 0), (center_u, view.shape[0] - 1), CENTER_BGR, 1)
        if classic is not None:
            overlay_waypoints(view, classic[0], classic[1], CLASSIC_BGR, grid)
        if model is not None:
            overlay_waypoints(view, model[0], model[1], MODEL_BGR, grid, radius=3)

    height = max(left.shape[0], view.shape[0])
    text = np.zeros((height, 330, 3), np.uint8)
    for i, (line, warn) in enumerate(lines):
        cv2.putText(text, line, (8, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    WARN_BGR if warn else TEXT_BGR, 1, cv2.LINE_AA)

    def pad(img):
        out = np.zeros((height, img.shape[1], 3), np.uint8)
        out[:img.shape[0]] = img
        return out
    return np.hstack([pad(left), pad(view), text])
