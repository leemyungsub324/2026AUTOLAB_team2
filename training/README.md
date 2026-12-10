# waypoint 모델 학습

차선 구간에서 BEV 한 장을 받아 waypoint 7점을 내는 모델을 만드는 절차다. ROS 패키지가 아니고, 학습은 GPU 가 있는 PC 나 Colab 에서 한다. IRCV 3주차 실습(`HYU_AEL_3week`)을 우리 트랙과 우리 인터페이스에 맞춘 것이다.

## 지금 모델 (12/3)

| 모델 | 폴더 | 근거 |
| --- | --- | --- |
| U-Net v1 | `models/unet_v1` | 12/1 녹화 5개, 검수 승인 307장 ([RESULTS_1201.md](week13/RESULTS_1201.md)) |
| ResNet-18 v3 | `models/resnet18_v3` | 같은 데이터 |

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup race.launch.py profile:=safe use_model:=true model_dir:=models/unet_v1 camera_serial:=25320907
```

- 학습·평가 코드와 재현 명령은 [week13/README.md](week13/README.md), 결과는 [RESULTS.md](week13/RESULTS.md)(11/24), [RESULTS_1201.md](week13/RESULTS_1201.md)(12/1).
- 이번 주 할 일은 [TODO/week15_PLANNING.md](../TODO/week15_PLANNING.md) (지난 카메라 할 일: [docs/archive/week14_CAMERA_old.md](../docs/archive/week14_CAMERA_old.md)). 처음 하는 사람의 단계별 안내는 [docs/archive/week12_CAMERA.md](../docs/archive/week12_CAMERA.md).
- 데이터·가중치·ONNX 는 커밋하지 않고 공유 드라이브로 주고받는다.


<details>
<summary>수업 실습(IRCV 3주차)과 다른 점</summary>

| | IRCV 3주차 | 우리 |
| --- | --- | --- |
| 모델 출력 | 1.0 m 앞의 한 점 (x, y) | 1.0~2.5 m 의 7점. 출력 14개 = [x1, y1, …, x7, y7] |
| 모델 입력 | BEV 380 × 300, BGR 0~1 | 같다 |
| 라벨 | `camsim/real.py` 의 `label_frame` | `perception/core/lane.py` 의 `lane_mask`, `lane_waypoints`. 주행 중 백업 경로와 같은 함수다 |
| BEV 만들기 | 왜곡 보정 → 640×400 → IPM | `perception/core/camera.py` 의 `bev_maps` 한 번. 같은 그림이 나온다 |
| 차에서 실행 | `ros2/waypoint_node.py` → `/waypoint` → `drive_node.py` → `/drive` | `lane_model` → `/lane_waypoints_model` → `lane_follow` → `/drive_lane` → `mode_manager` (AEB 를 거친다) |

라벨러와 주행 중 고전 검출이 같은 함수라서, 모델은 "고전 검출이 잘 될 때의 답"을 배우고 고전 검출은 주행 중 모델을 감시한다.

</details>

<details>
<summary>처음 설계한 절차 (녹화 → 라벨 → 학습 → 차에서 실행)</summary>

1. **rosbag**: `./scripts/record_bag.sh lane1`. 출발 전 곧은 구간에서 두 테이프가 보이게 3초 이상 서 있는다.
2. **카메라 위치 추정**: 정지 구간에서 두 테이프가 평행해지는 pitch 를 찾고, 실측 차선 폭으로 높이를 구한다 (수업 `real_ipm_lab` 노트북 3~4장). 결과를 `safe.yaml` 의 `cam_pitch_deg`, `cam_height_m` 에 넣는다. 시작값은 도면에서 왔다 ([docs/hardware.md](../docs/hardware.md)).
3. **BEV 와 라벨**: bag 의 영상마다 `bev_maps` + `cv2.remap` 으로 BEV 를 만들고, `lane_waypoints(lane_mask(bev))` 로 라벨을 만든다. `valid` 가 아니거나 선이 하나뿐인 프레임은 뺀다.
4. **학습**: 수업 `camsim/model.py` 의 `WaypointNet` 에서 마지막 층만 `Linear(256, 14)` 로 바꾼다. 조명·밝기 augmentation 을 쓴다. train/val 은 시간 구간으로 나눈다 (이웃 프레임이 양쪽에 섞이면 검증 점수가 부풀려진다).
5. **내보내기**: ONNX 로 내보내고 아래 폴더를 만든다.
6. **차에서 실행**: 폴더를 `models/current` 로 복사하고 `use_model:=true` 로 띄운다.

</details>

## 모델 폴더

```text
models/current/
├── model.onnx    입력 (1, 3, 380, 300) float32 BGR 0~1, 출력 (1, 14) = waypoint ÷ norm_m
└── meta.json     {"bev_size": [300, 380], "waypoint_dists_m": [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5], "norm_m": 1.0}
```

`waypoint_dists_m` 은 `safe.yaml` 의 `lane_detector.waypoint_dists_m` 과 같아야 한다. 다르면 `lane_follow` 가 모델을 쓰지 않고 고전 경로만 쓴다. `models/` 는 커밋하지 않고 공유 드라이브로 주고받는다.

## 차(Jetson)에서 필요한 것

```bash
pip3 install onnxruntime        # CPU 로 돈다. 수업 실습과 같다
```

GPU 로 돌리려면 Jetson 용 `onnxruntime-gpu` 를 설치한다. `safe.yaml` 의 `lane_model.providers` 순서대로 TensorRT(FP16) → CUDA → CPU 중 쓸 수 있는 것을 고른다. 처음 TensorRT 로 뜰 때는 엔진을 만드느라 몇 분 걸리고, 엔진은 모델 폴더에 저장돼 다음부터는 바로 뜬다.

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup race.launch.py camera_serial:=25320907 force_mode:=LANE use_model:=true
ros2 topic hz /lane_waypoints_model     # 목표 30 Hz 이상
```
