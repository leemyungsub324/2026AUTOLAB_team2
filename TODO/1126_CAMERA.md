# 📷 11/26 카메라 담당 TODO: 차선 함수 세 개

> **상황 (11/26)**: 시연 트랙 시뮬레이터가 가상 카메라 `/flir_camera/image_raw` (약 18 Hz)를 내고, 우리 `lane_detector` 가 받는다 ([SIM_STACK.md](../SIM_STACK.md)).
> 그런데 매 프레임 아래 경고가 난다.
>
> ```text
> [lane_detector_node-4] [WARN] [lane_detector]: lane_mask: 카메라 담당 구현 필요
> ```
>
> **지금 주행(GAP 하나로 전 구간)에는 이 함수들이 없어도 된다.** 테이프를 벽으로 바꾸는 `tape_points` 는 이미 구현되어 있어서, 경고가 나도 `/tape_points` 는 계속 나온다.
> 이 함수들은 **LANE 백업** (local_grid 가 죽어 `/scan_int` 가 끊겼을 때)과 **학습 라벨**에 쓰인다. 12/3 전에 끝내 둔다.

## 🚗 차가 움직이려면 꼭 필요한 것

| 어디서 | 할 일 | 비고 |
| --- | --- | --- |
| 시뮬레이터 | 없음 | `tape_points` 가 이미 구현돼 있다. 아래 차선 함수는 LANE 백업용이다 |
| 실차 | `ost.yaml` 체커보드 재보정 | 지금 값은 IRCV 예제 값이다. 틀리면 BEV 가 휘어 테이프 벽이 엉뚱한 곳에 찍히고, GAP 이 테이프를 넘거나 피한다 |
| 실차 | 테이프 HSV 값을 실제 bag 으로 맞추기 | `safe.yaml` 의 `tape_hsv_low`, `tape_hsv_high` (11/24 bag 기준 값이 들어 있다). 맞출 때 `test_tape.py` 가 통과해야 한다. 테이프가 안 잡히면 `/scan_int` 에 테이프 벽이 없어 트랙을 벗어난다 |
| 실차 | 카메라 높이·pitch 실측 → `mount.yaml` | BEV 거리 정확도. `mount.yaml` 한 곳에서만 고친다 |

| 순서 | 파일 | 함수 | 쓰이는 곳 |
| --- | --- | --- | --- |
| 1 | [lane.py](../src/perception/perception/core/lane.py#L35) | `lane_mask` | BEV → 노란 테이프 마스크. 이 경고의 원인 |
| 2 | [lane.py](../src/perception/perception/core/lane.py#L52) | `lane_waypoints` | 마스크 → `/lane_state` waypoint. 학습 라벨도 이것으로 만든다 |
| 3 | [lane_ctrl.py](../src/control/control/core/lane_ctrl.py#L56) | `pure_pursuit` | waypoint → 조향각. 비어 있으면 `lane_follow` 노드가 죽는다 (GAP 주행에는 영향 없음) |

구현 방법은 각 함수의 docstring에 있다. 수업 `camsim/real.py`, `camsim/pure_pursuit.py` 와 같은 순서다. 배경은 [week12_CAMERA.md](week12_CAMERA.md) 3-3절.

## 1. 테스트로 확인

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/perception/test/test_lane.py -q      # lane_mask, lane_waypoints
python3 -m pytest src/control/test/test_lane_ctrl.py -q    # pure_pursuit
```

xfailed가 xpassed로 바뀌면 맞은 것이다.

## 2. 시뮬레이터 카메라로 확인

[SIM_STACK.md](../SIM_STACK.md) "한눈에 보기" 대로 시연 트랙 시뮬레이터와 우리 노드를 띄운 뒤:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.$(basename $SHELL)
ros2 run rqt_image_view rqt_image_view /lane_bev                    # 우리가 만든 BEV
ros2 topic echo /lane_state                                         # valid, num_lines, waypoint
```

- `lane_mask: 카메라 담당 구현 필요` 경고가 사라지면 1, 2번 완료.
- 차선 구간에서 `num_lines` 가 2, 한쪽 테이프만 보이면 1이 나오는지 본다. 차선 구간에서 바로 시작하려면 시뮬레이터를 `sx:=-1.2 sy:=-3.4 stheta:=-1.5708` 로 띄운다.
- 가상 카메라는 실제 카메라와 같은 높이·pitch·K 를 쓰지만 조명과 테이프 색이 다르다. `hsv_low`, `hsv_high` 는 실제 bag으로 맞춘다.

## ✅ 체크리스트

- [ ] `lane_mask` 테스트 통과
- [ ] `lane_waypoints` 테스트 통과
- [ ] `pure_pursuit` 테스트 통과
- [ ] 시뮬레이터 차선 구간에서 `/lane_state` 의 waypoint 가 차선 가운데에 찍힘
- [ ] 실제 bag(11/24)으로 같은 확인
- [ ] 실차: `ost.yaml` 재보정, 테이프 HSV 실제 bag 으로 맞춤, `mount.yaml` 카메라 높이·pitch 실측
## 테이프 분할 모델: 결정 사항과 남은 결정 (11/27, reactive 브랜치 기준)

reactive 브랜치에서 카메라가 하는 일은 **노란 테이프를 벽 점(`/tape_points`)으로 바꾸는 것**이다.
waypoint(LANE)는 `/scan_int` 가 끊겼을 때만 쓰는 백업이라, waypoint 모델은 학습해도 평소 주행에 쓰이지 않는다.
그래서 학습 모델은 `perception/core/tape.py` 의 `yellow_mask`(HSV) 자리를 대신하는 **테이프 분할 모델**로 만든다.

```text
지금:   BEV → yellow_mask(HSV)              → label_tape_blobs → blob_points → /tape_points
바꾸면: BEV → 분할 모델 → 임계값(param)      → label_tape_blobs → blob_points → /tape_points  (뒤는 그대로)
```

HSV 가 틀리는 곳(노란 A형 안내판, 주황 콘, 덕트 반사, 조명 변화)을 모델이 걸러 주는 것이 목적이다.
두께 필터와 local_grid 의 LiDAR 확인은 모델을 써도 그대로 둔다.

### 1. 정한 것

| 항목 | 결정 | 이유 |
| --- | --- | --- |
| 카메라 해상도 | **480×300** (비닝 4, 센서 원래 비율 16:10) | 2.5 m 에서 5 cm 테이프가 약 6 px. 원본 1 px ≈ BEV 1 px(1 cm) 라 더 올려도 BEV 에 더해지는 정보가 거의 없다 |
| 화면 비율 | 16:10 그대로. 4:3 으로 자르지 않는다 | 가로 화각이 이미 모자라다 (1.0 m 에서 BEV 폭 ±1.5 m 가 영상 밖). 위쪽 약 45%(지평선 위·4 m 너머)는 안 쓰지만 세로 ROI 는 K 의 cy 가 바뀌어 지금은 하지 않는다 |
| 모델 입력 | BEV 380×300, BGR 0~1 | 카메라 해상도와 상관없이 BEV 크기는 고정. 모델 연산량은 카메라 해상도로 늘지 않는다 |
| 하는 일 | 테이프 이진 분할 (테이프 1 / 나머지 0) | 뒤에서 쓰는 것이 테이프뿐이다. 벽은 LiDAR 가 더 정확하다 |
| 신경망 | **U-Net + ResNet-18 인코더** (ImageNet 미리 학습) | 출력이 입력과 같은 해상도라 5 px 선이 산다. conv 만 있어 TensorRT FP16 에 잘 맞는다 |
| 프레임워크 | PyTorch + `segmentation_models_pytorch` | 수업 코드와 같고, ONNX 내보내기가 쉽다 |
| 학습 장소 | **구글 Colab (무료 T4)**. RunPod 은 쓰지 않는다 | 비용 |
| 배포 | ONNX → Orin 의 onnxruntime TensorRT 실행기, FP16 | `lane_model` 노드에 이미 있는 방식. INT8 은 지금 필요 없다 |

카메라 설정에서 고칠 것: `src/bringup/config/camera.yaml` 의 `binning_x/y` 가 3 으로 적혀 있지만 카메라가 4로 바꿔서 480×300 이 나온다. **4로 고친다.**

#### 왜 다른 신경망이 아닌가

| 신경망 | 판단 |
| --- | --- |
| 작은 U-Net (채널 16~128, 처음부터 학습) | 가장 가볍다. Orin 에서 속도가 모자랄 때의 대안 |
| U-Net + MobileNetV3 / EfficientNet-B0 | FLOPs 는 적지만 depthwise conv 라 Jetson GPU 에서 그만큼 빨라지지 않는다 |
| DeepLabV3+, LR-ASPP | 출력이 1/4~1/8 해상도라 5 cm 선이 뭉개진다 |
| SegFormer-B0 | 출력 1/4 해상도 + attention. 무겁고 배포가 까다롭다 |
| UFLD, CLRNet 등 차선 전용 | "차선 2줄"을 가정한다. 90° 코너, 테이프 끝의 점이 안 나온다 |
| YOLO-seg | 물체 단위 분할이라 길고 가는 선에 약하다 |

### 2. 라벨

| 값 | 뜻 |
| --- | --- |
| 1 | 노란 테이프의 바닥 부분 |
| 0 | 나머지. **노란 안내판, 콘, 덕트, 반사는 0 으로 분명히 칠한다** (모델을 쓰는 이유) |
| 255 | ignore. BEV 에서 카메라가 못 보는 검은 영역. 손실 계산에서 뺀다 |

- 선·바닥·측면·벽 다중 클래스는 하지 않는다. 클래스 수는 추론 속도에 거의 영향이 없지만, 서 있는 물체는 BEV(IPM)에서 길게 번져 위치를 믿을 수 없고, 라벨을 거의 다 손으로 칠해야 한다.
- 만드는 법: 잘 찍힌 프레임은 지금의 `yellow_mask` + `label_tape_blobs` 결과를 자동 라벨로 쓰고, 안내판·콘·덕트가 나온 프레임만 손으로 고친다 (CVAT 또는 간단한 OpenCV 브러시 스크립트).

### 3. 학습 설정 (Colab)

| 항목 | 값 |
| --- | --- |
| 손실 | BCE + Dice (테이프가 화면의 1~2% 라 BCE 만 쓰면 전부 배경으로 수렴하기 쉽다) |
| 옵티마이저 | AdamW, lr 1e-3, cosine 감소. 인코더는 lr 1/10 도 좋다 |
| 정밀도 | AMP (T4 에서 1.5~2배 빠르다) |
| 배치·에폭 | 16~32, 50~100. val 손실이 멈추면 조기 종료 |
| 색 augmentation | 밝기·대비·채도, 블러, 노이즈, 그림자. **hue 는 ±5 정도로 작게** (노란색이 정답 신호다) |
| 기하 augmentation | 좌우 뒤집기와 작은 이동만. BEV 는 1 px = 1 cm 실제 거리라 확대·원근 변형은 넣지 않는다 |
| 데이터 분할 | **bag 단위** (이웃 프레임이 train/val 에 섞이면 점수가 부풀려진다) |
| 어려운 예시 | 안내판·콘·덕트 프레임을 더 자주 뽑는다 (oversampling) |

Colab 주의점
- GPU 배정과 세션 시간은 보장되지 않는다. **매 에폭 체크포인트를 구글 드라이브에 저장하고, 끊긴 곳부터 다시 시작할 수 있게** 짠다.
- 데이터는 zip 하나로 드라이브에 두고, 세션마다 `/content` 로 복사해 푼다. 드라이브에서 한 장씩 읽으면 아주 느리다.
- BEV 는 Colab 에서 우리 레포를 특정 커밋으로 받아 `bev_maps` 와 `safe.yaml` 카메라 값으로 만든다. 차가 보는 BEV 와 같은 그림이어야 한다. 커밋 해시는 `meta.json` 에 적는다.

### 4. 모델 폴더 형식 (체크포인트 발행 약속)

- ONNX 입력 `(1, 3, 380, 300)` float32 BGR 0~1, batch 1 고정, opset 17.
- 380×300 → 384×320 패딩, ImageNet 정규화, 다시 380×300 으로 자르기를 **모두 모델 안(forward)** 에 넣는다. 차 쪽은 기존 `bev_to_input` 을 그대로 쓴다.
- 출력은 logit `(1, 1, 380, 300)`. 임계값은 모델에 넣지 않고 `safe.yaml` 파라미터로 둔다.

```text
models/tape/current/
├── model.onnx
└── meta.json
```

```json
{"task": "tape_seg", "bev_size": [300, 380], "bev_res_m": 0.01,
 "bev_x_range_m": [0.2, 4.0], "bev_y_range_m": [-1.5, 1.5],
 "cam_pitch_deg": 6.45, "cam_height_m": 0.221, "camera_size": [480, 300],
 "output": "logit", "train_bags": ["..."], "git_commit": "..."}
```

카메라 pitch·높이가 바뀌면 같은 380×300 이라도 다른 그림이 된다. 노드가 뜰 때 `meta.json` 과 `safe.yaml` 이 다르면 모델을 쓰지 않게 한다.
`models/` 는 커밋하지 않는다. 공유 드라이브에 `tape_v1_MMDD/` 처럼 버전 이름을 붙여 올리고, 차에서 `models/tape/current` 로 복사한다.

### 5. 배포 순서

```text
[Colab]  best.pt → 감싸기(패딩·정규화·자르기) → torch.onnx.export → onnxruntime(CPU)로 PyTorch 와 비교 → meta.json → 드라이브
[Orin]   models/tape/current 로 복사 → trtexec 로 속도·FP16 확인 → ROS 노드에서 TensorRT 실행기로 실행
```

> [!IMPORTANT]
> TensorRT 엔진은 **Orin 에서** 만든다. 엔진은 GPU 와 TensorRT 버전에 묶여서 Colab 에서 만든 엔진은 차에서 돌지 않는다. Colab 은 ONNX 까지만 만든다.

Orin 에서 확인:

```bash
cd ~/2026AUTOLAB_team2
/usr/src/tensorrt/bin/trtexec --onnx=models/tape/current/model.onnx --fp16   # 엔진이 만들어지는지, GPU Compute Time 이 15 ms 이하인지
```

- `data/samples/1124_bev` 의 BEV 몇 장으로 FP16 결과가 Colab FP32 결과와 같은 마스크인지 본다.
- Jetson 용 `onnxruntime-gpu` (JetPack 버전에 맞는 wheel) 가 필요하다. pip 기본 `onnxruntime-gpu` 는 Jetson 에서 돌지 않는다.
- 노드 로그의 실행 장치가 `TensorrtExecutionProvider` 인지 확인한다. CPU 로 떨어지면 오류 없이 느려지기만 한다. 처음 뜰 때는 엔진을 만드느라 몇 분 걸린다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic hz /tape_points   # 목표 15 Hz 이상. 느리면 모델보다 앞단(Bayer→BGR, remap, cv_bridge)을 먼저 의심한다
```

onnxruntime TensorRT 실행기가 말썽이면 대안: `trtexec` 로 `.engine` 을 만들고 TensorRT Python API 로 직접 돌린다 (노드 코드가 더 필요하다).

### 6. 아직 정할 것

| # | 할 일 | 누구 |
| --- | --- | --- |
| 1 | **덕트 높이 실측.** LiDAR 스캔 평면이 지면에서 약 15.4 cm (판 0.094 + 레이저 0.0596). 덕트가 이보다 낮거나 아슬아슬하면 LiDAR 가 덕트를 못 본다. 그러면 LiDAR 높이를 낮추거나 카메라 라벨 정의를 다시 정해야 한다. **라벨 정의 확정 전에 먼저 잰다** | 하드웨어·카메라 |
| 2 | **안내판·콘·덕트가 테이프 옆에 찍힌 bag 녹화** (노출 5000 µs 고정). 없으면 모델이 HSV 보다 나은지 확인할 수 없다 | 카메라 |
| 3 | 시연 트랙에 노란색 말고 다른 테이프·정지선이 있는지 확인 | 카메라 |
| 4 | 합격 기준 합의. 제안: val bag 에서 안내판·콘 위 테이프 점 0개, 테이프 재현율 ≥ HSV, Orin `trtexec` FP16 15 ms 이하 | 카메라·총괄 |
| 5 | 차 쪽 연결. 제안: `/lane_bev` → `tape_model` 노드 → `/tape_points`, 모델이 있으면 `lane_detector` 의 HSV 테이프 발행을 파라미터로 끈다. **`docs/interfaces.md` 를 먼저 고친다** (규칙 5) | 총괄과 합의 |
| 6 | Orin 의 JetPack 버전 확인, Jetson 용 `onnxruntime-gpu` 설치, TensorRT 실행기가 잡히는지 확인 | 카메라 |

순서: HSV 경로로 실차 완주 → 덕트 높이·어려운 bag 확보 → 라벨 → Colab 학습 → Orin 배포. 12/3 점검 전까지는 완주가 먼저다.
