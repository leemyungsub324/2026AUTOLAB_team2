"""카메라 기하: 지면 ↔ 이미지 ↔ BEV(위에서 내려다본 그림). rclpy import 금지. (총괄, 구현 완료)

IRCV 3주차 `camsim/real.py`, `camsim/camera.py` 와 이름과 규약이 같다. 수업 노트북에서 구한
pitch, 높이를 그대로 넣을 수 있다.

좌표계
- 차량(지면): 후륜축 중심(base_link)이 원점. x 전방, y 왼쪽, z 위. 지면은 z = 0. 단위 m.
- 카메라: x 오른쪽, y 아래, z 전방 (OpenCV).
- 이미지: u 오른쪽, v 아래 (px).
- BEV 격자: 위쪽 = 전방, 왼쪽 = 차 왼쪽(+y). 열 u = (y_max − y) / res, 행 v = (x_max − x) / res.

pitch 는 아래로 숙인 각도가 + 이다.
"""
import cv2
import numpy as np

# pitch 0 일 때 차량 → 카메라 축 대응: x_c = −y_v, y_c = −z_v, z_c = x_v
_R_VEHICLE_TO_CAMERA = np.array([
    [0.0, -1.0, 0.0],
    [0.0, 0.0, -1.0],
    [1.0, 0.0, 0.0],
])


def scale_intrinsics(K, src_size, dst_size):
    """영상을 src_size → dst_size (가로, 세로)로 줄였을 때의 K. 3×3 비닝도 같은 식이다."""
    scale_x = dst_size[0] / src_size[0]
    scale_y = dst_size[1] / src_size[1]
    return np.diag([scale_x, scale_y, 1.0]) @ np.asarray(K, dtype=float)


def camera_pose(pitch_deg, height_m, cam_x_m):
    """차량 → 카메라 변환 (R, t). p_camera = R · p_vehicle + t."""
    pitch = np.radians(pitch_deg)
    tilt = np.array([
        [1.0, 0.0, 0.0],
        [0.0, np.cos(pitch), -np.sin(pitch)],
        [0.0, np.sin(pitch), np.cos(pitch)],
    ])
    R = tilt @ _R_VEHICLE_TO_CAMERA
    t = -R @ np.array([cam_x_m, 0.0, height_m])
    return R, t


def ground_homography(K, pitch_deg, height_m, cam_x_m):
    """지면 (x, y, 1) → 왜곡 없는 이미지 (u, v, w) 로 가는 3×3 행렬.

    Args:
        K: 3×3 카메라 행렬 (이 이미지 해상도의 값)
        pitch_deg: 아래로 숙인 각도 (도)
        height_m: 지면에서 렌즈 중심까지의 높이 (m)
        cam_x_m: 후륜축에서 렌즈 중심까지의 전방 거리 (m)
    """
    R, t = camera_pose(pitch_deg, height_m, cam_x_m)
    H = np.asarray(K, dtype=float) @ np.column_stack([R[:, 0], R[:, 1], t])
    return H / np.linalg.norm(H)


def ground_to_image(points, H_ground_to_image):
    """지면 점 (N, 2) [x, y] → 이미지 픽셀 (N, 2) [u, v]. 카메라 뒤의 점은 NaN."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    uvw = np.column_stack([points, np.ones(len(points))]) @ H_ground_to_image.T
    # ground_homography 는 양수로만 정규화하므로 w 는 카메라 앞에서 + 이다.
    with np.errstate(divide='ignore', invalid='ignore'):
        uv = uvw[:, :2] / uvw[:, 2:3]
    uv[uvw[:, 2] <= 0.0] = np.nan
    return uv


def image_to_ground(pixels, H_ground_to_image):
    """이미지 픽셀 (N, 2) [u, v] → 지면 점 (N, 2) [x, y]. 지평선 위의 픽셀은 쓰면 안 된다."""
    pixels = np.asarray(pixels, dtype=float).reshape(-1, 2)
    xyw = np.column_stack([pixels, np.ones(len(pixels))]) @ np.linalg.inv(H_ground_to_image).T
    return xyw[:, :2] / xyw[:, 2:3]


def horizon_row(K, pitch_deg):
    """무한히 먼 지면이 찍히는 행 v. 이보다 위(작은 v)는 지면이 아니다."""
    return float(K[1][2] - K[1][1] * np.tan(np.radians(pitch_deg)))


def grid_size(x_range, y_range, res):
    """BEV 격자의 (가로, 세로) 픽셀 수."""
    return (int(round((y_range[1] - y_range[0]) / res)),
            int(round((x_range[1] - x_range[0]) / res)))


def grid_matrix(x_range, y_range, res):
    """지면 (x, y, 1) → BEV 픽셀 (u, v, 1) 로 가는 3×3 행렬."""
    return np.array([
        [0.0, -1.0 / res, y_range[1] / res],
        [-1.0 / res, 0.0, x_range[1] / res],
        [0.0, 0.0, 1.0],
    ])


def ground_to_grid(points, x_range, y_range, res):
    """지면 점 (N, 2) [x, y] → BEV 픽셀 (N, 2) [u, v] (실수)."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    return np.column_stack([
        (y_range[1] - points[:, 1]) / res,
        (x_range[1] - points[:, 0]) / res,
    ])


def grid_to_ground(rows, cols, x_range, y_range, res):
    """BEV 픽셀의 (행, 열) → 지면 점 (N, 2) [x, y]. 픽셀 중심을 쓴다."""
    rows = np.asarray(rows, dtype=float)
    cols = np.asarray(cols, dtype=float)
    return np.column_stack([
        x_range[1] - (rows + 0.5) * res,
        y_range[1] - (cols + 0.5) * res,
    ])


def bev_maps(K, D, image_size, pitch_deg, height_m, cam_x_m, x_range, y_range, res):
    """카메라 원본 영상 → BEV 로 가는 cv2.remap 표를 만든다. 시작할 때 한 번만 계산한다.

    왜곡 보정과 IPM을 한 번의 remap으로 합친 것이다. 결과는 "왜곡 보정(새 K = 원래 K) 후
    warpPerspective" 한 수업 방식과 같은 그림이고, 보간을 한 번만 해서 더 선명하고 빠르다.

        map_u, map_v = bev_maps(...)
        bev = cv2.remap(image, map_u, map_v, cv2.INTER_LINEAR)

    카메라가 볼 수 없는 칸(카메라 뒤, 화각 밖)은 −1 이라서 remap 결과가 검정(0)이 된다.

    Args:
        K, D: 이 해상도의 카메라 행렬과 왜곡 계수 (plumb_bob)
        image_size: (가로, 세로) px
        pitch_deg, height_m, cam_x_m: ground_homography 와 같다
        x_range, y_range: BEV가 덮는 지면 범위 [min, max] (m)
        res: BEV 한 픽셀의 크기 (m)

    Returns:
        (map_u, map_v): BEV 크기 (세로, 가로)의 float32 배열 두 개
    """
    width, height = grid_size(x_range, y_range, res)
    rows, cols = np.mgrid[0:height, 0:width]
    ground = grid_to_ground(rows.ravel(), cols.ravel(), x_range, y_range, res)
    points = np.column_stack([ground, np.zeros(len(ground))])

    K = np.asarray(K, dtype=float)
    R, t = camera_pose(pitch_deg, height_m, cam_x_m)
    in_camera = points @ R.T + t
    depth = in_camera[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        ideal_u = K[0, 0] * in_camera[:, 0] / depth + K[0, 2]
        ideal_v = K[1, 1] * in_camera[:, 1] / depth + K[1, 2]
    # 왜곡 다항식은 화각 밖에서 값이 접혀서 엉뚱한 픽셀을 가리킨다. 왜곡 없는 투영이
    # 영상 안에 있는 칸만 쓴다. (수업의 "왜곡 보정 영상에서 IPM"이 보는 영역과 같다.)
    visible = ((depth > 0.0) & (ideal_u >= 0.0) & (ideal_u <= image_size[0] - 1)
               & (ideal_v >= 0.0) & (ideal_v <= image_size[1] - 1))

    maps = np.full((len(points), 2), -1.0, dtype=np.float32)
    if np.any(visible):
        rvec, _ = cv2.Rodrigues(R)
        distorted, _ = cv2.projectPoints(
            points[visible], rvec, t, K, np.asarray(D, dtype=float))
        maps[visible] = distorted.reshape(-1, 2)
    return maps[:, 0].reshape(height, width), maps[:, 1].reshape(height, width)
