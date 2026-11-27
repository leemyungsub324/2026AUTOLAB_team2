# perception

센서 원본을 제어기가 쓰기 좋은 형태로 바꾸는 패키지다.

- LiDAR: 드라이버의 스캔을 REP-103 좌표로 정리한다 (`scan_filter`).
- 카메라: 영상을 위에서 내려다본 그림(BEV)으로 펴고, 노란 테이프를 벽 점(`/tape_points`, local_grid 가 쓴다)과 waypoint(`/lane_state`, LANE 백업)로 바꾼다 (`lane_detector`).
- 학습 모델: BEV 로 waypoint 를 예측한다 (`lane_model`, 선택).

## 폴더 구성

```text
perception/
├── perception/
│   ├── scan_filter_node.py     노드: /scan → /scan_filtered
│   ├── lane_detector_node.py   노드: /image_raw → /lane_bev, /lane_state, /tape_points
│   ├── lane_model_node.py      노드: /lane_bev → /lane_waypoints_model
│   ├── ros_utils.py            모든 패키지의 노드가 같이 쓰는 보조 함수 (spin_node, load_params, scan_to_numpy)
│   ├── calib_io.py             파일 읽기 (ost.yaml, meta.json). core 밖에 둔다
│   └── core/                   알고리즘. 순수 함수, rclpy 없음
│       ├── scan_utils.py       스캔 정규화, 시야 자르기, 클러스터링, 장애물 찾기
│       ├── camera.py           지면 ↔ 이미지 ↔ BEV 기하 (구현 완료)
│       ├── lane.py             BEV → 테이프 마스크 → waypoint
│       ├── tape.py             BEV → 테이프 벽 점 (구현 완료)
│       ├── model_io.py         모델 입력·출력 변환 (구현 완료)
│       ├── scan_stats.py       rosbag 스캔 통계 (scripts/scan_report.py 가 쓴다)
│       └── synth.py            테스트용 가짜 스캔 생성기
└── test/                       core 함수 테스트
```

`ros_utils.py` 는 control, mode_manager 노드도 가져다 쓴다. 그래서 다른 패키지가 perception 에 의존한다.

## 파이프라인

```text
[ydlidar 드라이버] /scan ──→ scan_filter ──→ /scan_filtered ──→ local_grid, mode_manager

[카메라 드라이버] /flir_camera/image_raw
        │  (launch 가 /image_raw 로 연결)
        ▼
  lane_detector ──→ /lane_state ─────────────────────────→ lane_follow (LANE 백업)
        ├──→ /tape_points ──→ local_grid ──→ /scan_int ──→ gap_follow, wall_follow
        │
        └──→ /lane_bev ──→ lane_model ──→ /lane_waypoints_model ──→ lane_follow
                           (use_model:=true 일 때만)
```

### scan_filter

| | |
| --- | --- |
| 구독 | `/scan` (LaserScan, best-effort) |
| 발행 | `/scan_filtered` (LaserScan, best-effort) |
| core | `scan_utils.normalize_scan` → `scan_utils.crop_fov` |

스캔마다 다음을 한다.

1. 장착 보정: `yaw_offset_deg` 만큼 돌리고, `flip` 이면 좌우를 뒤집는다. **장착 보정은 여기서만 한다.**
2. 각도 0 = 정면, 반시계 + 인 격자로 옮긴다 (REP-103).
3. `range_min`~`range_max` 밖의 값(TEA 는 무효 빔을 0.0으로 낸다)을 NaN 으로 바꾼다.
4. 정면 기준 `fov_deg` 안의 빔만 남긴다.

### lane_detector

| | |
| --- | --- |
| 구독 | `/image_raw` (Image, RELIABLE). launch 가 `/flir_camera/image_raw` 로 연결 |
| 발행 | `/lane_state` (msgs/LaneState), `/tape_points` (PointCloud2, 매 프레임), `/lane_bev` (Image bgr8, 구독자가 있을 때만) |
| core | `camera.bev_maps`, `tape.tape_points`, `lane.lane_mask`, `lane.lane_waypoints` |

1. 처음 영상이 오면 `ost.yaml`(카메라 보정)과 카메라 높이·pitch 로 remap 표를 한 번 만든다. 보정 해상도의 K 를 실제 영상 해상도로 줄인다 (`scale_intrinsics`).
2. 프레임마다 `cv2.remap` 한 번으로 왜곡 보정과 IPM 을 같이 해서 BEV(380 × 300 px, 1 cm/px)를 만든다.
3. BEV 에서 HSV 로 노란 테이프 마스크를 만들고 (`lane_mask`), 중심선 위 waypoint 를 구한다 (`lane_waypoints`).
4. waypoint 를 후륜축 기준 m 단위로 `/lane_state` 에 낸다. 못 찾으면 `valid=false`.
5. 같은 BEV 에서 `tape_points` 로 테이프 벽 점을 `/tape_points` 에 낸다. 차선 함수(`lane_mask`, `lane_waypoints`)가 아직 stub 이어도 이것은 계속 나온다.

### lane_model (선택)

| | |
| --- | --- |
| 구독 | `/lane_bev` |
| 발행 | `/lane_waypoints_model` (msgs/LaneState) |
| core | `model_io.bev_to_input`, `model_io.output_to_waypoints` |

`model_dir` 의 `model.onnx` 를 onnxruntime 으로 돌린다. Jetson 에서는 TensorRT(FP16) → CUDA → CPU 순으로 쓸 수 있는 장치를 고른다. BEV 크기가 `meta.json` 의 `bev_size` 와 다르면 추론하지 않는다. 이 노드가 죽어도 lane_follow 는 `/lane_state` 로 계속 달린다. 학습 방법은 [training/README.md](../../training/README.md).

## 노드 하나만 띄워 보기

보통은 `bringup` 의 launch 로 띄운다. 노드 하나만 시험할 때는 레포 루트에서 다음처럼 한다.

```bash
export ROS_DOMAIN_ID=2               # 2조 도메인
source install/setup.bash            # 빌드한 패키지 불러오기
# scan_filter: safe.yaml 의 scan_filter 값으로 띄운다
ros2 run perception scan_filter_node --ros-args --params-file src/bringup/config/safe.yaml
# lane_detector: 보정 파일 경로와 카메라 토픽을 직접 넘긴다
ros2 run perception lane_detector_node --ros-args --params-file src/bringup/config/safe.yaml \
  -p calib_file:=$PWD/src/bringup/config/ost.yaml -r /image_raw:=/flir_camera/image_raw
```

## 담당 함수와 테스트

| 담당 | 함수 | 테스트 |
| --- | --- | --- |
| 라이다 | `scan_utils.cluster_scan`, `scan_utils.find_obstacles` | `test_scan_utils.py` |
| 카메라 | `lane.lane_mask`, `lane.lane_waypoints` | `test_lane.py` |

구현 방법은 각 함수의 docstring 에 있다. 테스트는 ROS 없이 돈다.

```bash
python3 -m pytest src/perception     # perception 전체 테스트
```
